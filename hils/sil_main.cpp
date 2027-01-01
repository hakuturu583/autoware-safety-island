// SPDX-License-Identifier: Apache-2.0
// The Safety Island's controller node as an ECU of hilspy (software in the loop).
//
//   si_sil vp vp | si_sil si autoware | si_sil si vp     (mode, trajectory source)
//
// One step is 10 ms. CAN frames (safety_island.dbc) stand for DDS samples: a
// frame that arrives becomes one sample of its topic. Small integers choose
// what a CAN signal cannot carry (NaN, source identity, trajectory shape).
#define HILSPY_SIL_IMPLEMENTATION
#include "hilspy_sil.h"

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

#include "autoware/trajectory_follower_node/controller_node.hpp"

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
// 1 us later for the control timer than for the callbacks of the same step,
// so an age that equals its timeout is past it, whatever double rounds to.
int64_t g_late_ns = 0;
std::string g_mode, g_source;
ApprovedRequestMsg g_out{};
bool g_has_out = false;
bool g_ready = false;
bool g_bad_steer = false, g_bad_odom = false, g_bad_accel = false;  // the last report is no number
int g_blind_ticks = 0;  // NORMAL although one is, past the longest timeout (0.5 s)
int g_hold_ticks = 0;  // HOLD although every input has come, and is a number

int64_t sil_ns() {return static_cast<int64_t>(hils_now_ns()) + g_late_ns;}

int64_t bits(const hils_can_frame & f, unsigned start, unsigned size, bool is_signed = false)
{
  uint64_t raw = 0;
  std::memcpy(&raw, f.data, 8);
  raw = (raw >> start) & ((size == 64) ? ~0ULL : ((1ULL << size) - 1));
  if (is_signed && (raw >> (size - 1)) != 0) {raw |= ~((1ULL << size) - 1);}
  return static_cast<int64_t>(raw);
}
void put(hils_can_frame & f, unsigned start, unsigned size, int64_t v)
{
  uint64_t raw = 0;
  std::memcpy(&raw, f.data, 8);
  raw |= (static_cast<uint64_t>(v) & ((1ULL << size) - 1)) << start;
  std::memcpy(f.data, &raw, 8);
}

template<typename T>
void deliver(const char * topic, const T & m) {sil::inbox[topic] = std::make_shared<T>(m);}

builtin_interfaces_msg_Time stamp_ms(double ms)
{
  builtin_interfaces_msg_Time t{};
  t.sec = static_cast<int32_t>(std::floor(ms / 1000.0));
  t.nanosec = static_cast<uint32_t>(std::lround(ms - 1000.0 * std::floor(ms / 1000.0)) * 1000000);
  return t;
}

// What VisionPilot's process would count.
struct Producer
{
  uint32_t session = 1;
  uint64_t cycle = 100;
  double stamp = 1.0e6;  // ms

  void next(int id, uint32_t & s, uint64_t & c, builtin_interfaces_msg_Time & t)
  {
    switch (id) {
      case 1: break;                                            // the same message again
      case 2: ++cycle; break;                                   // a new cycle on the old frame
      case 3: --cycle; stamp += 100; break;                     // the cycle goes back
      case 4: ++cycle; stamp -= 100; break;                     // the frame goes back
      case 5: ++session; cycle = 1; stamp += 100; break;        // VisionPilot restarted
      default: ++cycle; stamp += 100; break;
    }
    s = id == 6 ? session - 1 : session;                        // a late one of the old session
    c = cycle;
    t = stamp_ms(stamp);
    if (id == 7) {t.nanosec = 1000000000u;}                     // not a time
  }
} g_vp;

double g_ego_x = 0.0, g_ego_yaw = 0.0;
builtin_interfaces_msg_Time g_ego_stamp{};
double g_plan_ms = 1.0e6;
std::vector<TrajectoryPointMsg> g_points;
std::vector<double> g_horizon;

void on_trajectory(const hils_can_frame & f)
{
  // All signals 0: 20 points, 1 m apart, 5 m/s, straight on from the vehicle.
  const int n = static_cast<int>(std::max<int64_t>(0, 20 + bits(f, 0, 6, true)));
  const double spacing = 1.0 + bits(f, 6, 8, true) * 0.01, speed = 5.0 + bits(f, 14, 9, true) * 0.1;
  const double offset = bits(f, 23, 8, true) * 0.05, heading = bits(f, 31, 8, true) * 0.025;
  const double curvature = bits(f, 39, 8, true) * 0.002;
  const int shape = static_cast<int>(bits(f, 47, 3)), id = static_cast<int>(bits(f, 50, 2));
  g_points.assign(n, TrajectoryPointMsg{});
  double x = g_ego_x - offset * std::sin(g_ego_yaw), y = offset * std::cos(g_ego_yaw);
  double yaw = g_ego_yaw + heading;
  for (int i = 0; i < n; ++i) {
    auto & p = g_points[i];
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.orientation.z = std::sin(yaw / 2);
    p.pose.orientation.w = std::cos(yaw / 2);
    p.longitudinal_velocity_mps = static_cast<float>(speed);
    const bool stay = shape == 2 || (shape == 1 && i == 0) || (shape == 3 && i == n - 2);
    if (!stay) {x += spacing * std::cos(yaw); y += spacing * std::sin(yaw); yaw += spacing * curvature;}
    if (shape == 4) {p.pose.orientation.w = p.pose.orientation.z = 0.0;}   // never filled in
    if (shape == 5 && i == n / 2) {p.longitudinal_velocity_mps = static_cast<float>(kNaN);}
    if (shape == 6 && i == n - 1) {p.longitudinal_velocity_mps = 0.0f;}    // stop at the end
    if (shape == 7 && i >= n / 2) {p.longitudinal_velocity_mps = 0.0f;}    // stop half-way
  }
  g_plan_ms += id == 0 ? 100 : id == 2 ? -100 : 0;
  TrajectoryMsg_Raw m{};
  m.header.stamp = stamp_ms(g_plan_ms);
  m.points._length = m.points._maximum = n;
  m.points._buffer = g_points.data();
  deliver("/planning/trajectory", m);
}

void on_reference(const hils_can_frame & f)
{
  DrivingReferenceMsg m{};
  m.valid = m.path_valid = m.has_source_stamp = true;
  m.path_a = bits(f, 0, 8, true) * 0.001;
  m.path_b = bits(f, 8, 8, true) * 0.01;
  m.path_c = bits(f, 16, 8, true) * 0.05;
  m.path_x_max_m = 25.0 + bits(f, 24, 8, true) * 0.2;
  const double v0 = 5.0 + bits(f, 32, 8, true) * 0.1, v1 = 5.0 + bits(f, 40, 8, true) * 0.1;
  const int n = static_cast<int>(std::max<int64_t>(0, 10 + bits(f, 48, 5, true)));
  m.horizon_dt_s = 0.05;
  g_horizon.assign(n, v0);
  for (int i = 1; i < n; ++i) {g_horizon[i] = v0 + (v1 - v0) * i / (n - 1);}
  m.speed_horizon_mps._length = m.speed_horizon_mps._maximum = n;
  m.speed_horizon_mps._buffer = g_horizon.data();
  m.session = 1;
  m.cycle = ++g_vp.cycle;
  m.source_stamp = g_ego_stamp;  // the frame of the last ego sample
  deliver("/vehicle/driving_reference", m);
}

void on_frame(const hils_can_frame & f)
{
  switch (f.id) {
    case 0x10: {
        SteeringReportMsg m{};
        g_bad_steer = bits(f, 16, 1) != 0;
        m.steering_tire_angle =
          bits(f, 16, 1) ? static_cast<float>(kNaN) : static_cast<float>(bits(f, 0, 16, true) / 1000.0);
        return deliver("/vehicle/status/steering_status", m);
      }
    case 0x11: {
        OdometryMsg m{};
        g_bad_odom = bits(f, 16, 1) != 0;
        m.twist.twist.linear.x = bits(f, 16, 1) ? kNaN : bits(f, 0, 16, true) / 10.0;
        g_ego_x = bits(f, 17, 11, true) * 0.05;
        g_ego_yaw = bits(f, 28, 9, true) * 0.0125;
        m.pose.pose.position.x = g_ego_x;
        m.pose.pose.orientation.z = std::sin(g_ego_yaw / 2);
        m.pose.pose.orientation.w = std::cos(g_ego_yaw / 2);
        m.header.stamp = g_ego_stamp = stamp_ms(1.0e6 + hils_now_ns() / 1e6);
        return deliver("/localization/kinematic_state", m);
      }
    case 0x12: {
        AccelWithCovarianceStampedMsg m{};
        g_bad_accel = bits(f, 16, 1) != 0;
        m.accel.accel.linear.x = bits(f, 16, 1) ? kNaN : bits(f, 0, 16, true) / 100.0;
        return deliver("/localization/acceleration", m);
      }
    case 0x13: {
        OperationModeStateMsg m{};
        m.mode = bits(f, 1, 1) ? OPERATION_MODE_STATE_STOP : OPERATION_MODE_STATE_AUTONOMOUS;
        m.is_autoware_control_enabled = bits(f, 0, 1) == 0;
        return deliver("/system/operation_mode/state", m);
      }
    case 0x14: return deliver("/safety_island/vp_heartbeat", Float64StampedMsg{});
    case 0x15: {
        BoolMsg m{};
        m.data = bits(f, 0, 1) != 0;
        return deliver("/control/safety_island/reenable", m);
      }
    case 0x20: {
        DrivingCommandMsg m{};
        g_vp.next(static_cast<int>(bits(f, 40, 3)), m.session, m.cycle, m.source_stamp);
        m.valid = bits(f, 45, 1) == 0;
        m.has_source_stamp = bits(f, 46, 1) == 0;
        m.steering_tire_angle_rad = bits(f, 0, 12, true) / 1000.0;
        m.target_speed_mps = bits(f, 12, 12, true) / 10.0;
        m.acceleration_mps2 = bits(f, 24, 12, true) / 100.0;
        const auto bad = bits(f, 43, 2);
        if (bad == 1) {m.steering_tire_angle_rad = kNaN;}
        if (bad == 2) {m.target_speed_mps = kNaN;}
        if (bad == 3) {m.acceleration_mps2 = std::numeric_limits<double>::infinity();}
        return deliver("/vehicle/driving_command", m);
      }
    case 0x21: return on_trajectory(f);
    case 0x22: return on_reference(f);
  }
}

// The state of the output, every step: Approved (0x30), and what must never be (0x31).
void send_output()
{
  hils_can_frame f{}, c{};
  f.id = 0x30;
  c.id = 0x31;
  f.len = c.len = 8;
  const auto & lat = g_out.control.lateral;
  const auto & lon = g_out.control.longitudinal;
  const bool finite = std::isfinite(lat.steering_tire_angle) &&
    std::isfinite(lat.steering_tire_rotation_rate) && std::isfinite(lon.velocity) &&
    std::isfinite(lon.acceleration);
  put(f, 0, 2, g_has_out ? g_out.decision : 3);
  put(f, 2, 6, g_out.fault_id & 63);
  put(f, 8, 16, g_out.output_sequence & 0xffff);
  put(f, 56, 1, finite ? 0 : 1);
  if (finite) {
    put(f, 24, 12, std::lround(lat.steering_tire_angle * 1000.0));
    put(f, 36, 10, std::lround(lon.velocity * 10.0));
    put(f, 46, 10, std::lround(lon.acceleration * 50.0));
  }
  if (g_mode == "vp") {hils_can_send(0, &f); return;}
  put(c, 0, 1, finite ? 0 : 1);
  put(c, 1, 1, g_hold_ticks > 1);
  put(c, 2, 1, g_blind_ticks > 5);
  hils_can_send(0, &c);
}
}  // namespace

// The simulation's time in place of the computer's.
std::chrono::steady_clock::time_point std::chrono::steady_clock::now() noexcept
{
  return time_point(nanoseconds(1000000000LL + sil_ns()));
}
std::chrono::system_clock::time_point std::chrono::system_clock::now() noexcept
{
  return time_point(duration_cast<duration>(nanoseconds(1700000000000000000LL + sil_ns())));
}
extern "C" int usleep(useconds_t) {return 0;}
// The controller's own std::exit() ends the whole Safety Island: say where it was.
extern "C" void __sanitizer_print_stack_trace() __attribute__((weak));
extern "C" void exit(int status)
{
  std::fprintf(stderr, "SIL: exit(%d) called\n", status);
  if (__sanitizer_print_stack_trace) {__sanitizer_print_stack_trace();}
  std::_Exit(status ? 70 + status : 0);
}
extern "C" const char * __asan_default_options() {return "detect_leaks=0:exitcode=99";}
extern "C" const char * __ubsan_default_options() {return "print_stacktrace=1";}

void sil::next_step()
{
  static bool started = false;
  if (started) {send_output();}
  started = true;
  g_late_ns = 0;
  if (!hils_tick()) {std::_Exit(0);}
  sil::inbox.clear();
  hils_can_frame f;
  while (hils_can_receive(0, &f)) {on_frame(f);}
  static bool steer = false, odom = false, accel = false, mode = false, plan = false;
  steer |= !g_bad_steer && sil::inbox.count("/vehicle/status/steering_status") != 0;
  odom |= !g_bad_odom && sil::inbox.count("/localization/kinematic_state") != 0;
  accel |= !g_bad_accel && sil::inbox.count("/localization/acceleration") != 0;
  mode |= sil::inbox.count("/system/operation_mode/state") != 0;
  if (const auto it = sil::inbox.find("/planning/trajectory"); it != sil::inbox.end()) {
    plan |= static_cast<const TrajectoryMsg_Raw *>(it->second.get())->points._length >= 3;
  }
  g_ready = steer && odom && accel && mode && plan;
}
void DDS::after_callbacks() {g_late_ns = 1000;}

void sil::published(const std::string & topic, const void * sample)
{
  if (topic != "/control/safety_island/approved_request") {return;}
  g_out = *static_cast<const ApprovedRequestMsg *>(sample);
  g_has_out = true;
  std::fprintf(
    stderr, "SIL: %.2f decision %u fault %u steer %.4f velocity %.2f accel %.2f\n",
    hils_now_ns() * 1e-9, g_out.decision, g_out.fault_id, g_out.control.lateral.steering_tire_angle,
    g_out.control.longitudinal.velocity, g_out.control.longitudinal.acceleration);
  const bool hold = g_out.decision == SIR_DECISION_HOLD;
  const bool blind = g_out.decision == SIR_DECISION_NORMAL && (g_bad_steer || g_bad_odom || g_bad_accel);
  g_blind_ticks = blind ? g_blind_ticks + 1 : 0;
  g_hold_ticks = hold && g_ready ? g_hold_ticks + 1 : 0;
}

int main(int argc, char ** argv)
{
  using autoware::motion::control::trajectory_follower_node::Controller;
  using autoware::motion::control::trajectory_follower_node::StartupConfig;
  if (argc != 3) {return 2;}
  g_mode = argv[1];
  g_source = argv[2];
  const char * log = std::getenv("SI_SIL_LOG");
  if (!std::freopen(log ? log : "/dev/null", "a", stderr)) {return 2;}
  std::setvbuf(stderr, nullptr, _IONBF, 0);  // a crash must not lose the last lines
  static Controller controller(StartupConfig::fromValues(argv[1], argv[2]));
  controller.spin();
  controller.wait_for_completion();
  return 0;
}
