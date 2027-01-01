#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Writes the network description, the reference charts and the system files.

vp.chart.json is the supervisor of documentation/design/vp_si_control_contract.rst
in VP_CONTROL, written from that document and topics.rst, not from the code.
follower.chart.json says only what must never be seen of SI_CONTROL: the chart
cannot know what the MPC computes.
"""
import json
from pathlib import Path

HERE = Path(__file__).parent
MESSAGES = {  # name: (id, cycle ms, sender, {signal: (start, size, signed, factor, min, max, items)})
    "Steering": (0x10, 100, "HOST", {"Angle": (0, 16, 1, 0.001, -0.8, 0.8), "Bad": (16, 1, 0, 1, 0, 1)}),
    "Odometry": (0x11, 50, "HOST", {"Speed": (0, 16, 1, 0.1, -5, 70), "Bad": (16, 1, 0, 1, 0, 1),
                                    "X": (17, 11, 1, 0.05, -51, 51), "Yaw": (28, 9, 1, 0.0125, -3.2, 3.1875)}),
    "Acceleration": (0x12, 50, "HOST", {"X": (0, 16, 1, 0.01, -6, 6), "Bad": (16, 1, 0, 1, 0, 1)}),
    "OperationMode": (0x13, 100, "HOST", {"Disabled": (0, 1, 0, 1, 0, 1), "Stop": (1, 1, 0, 1, 0, 1)}),
    "Heartbeat": (0x14, 100, "HOST", {"Unused": (0, 1, 0, 1, 0, 1)}),
    "Reenable": (0x15, 100, "HOST", {"Press": (0, 1, 0, 1, 0, 1)}),
    "Command": (0x20, 100, "HOST", {
        "Steer": (0, 12, 1, 0.001, -0.8, 0.8), "Speed": (12, 12, 1, 0.1, -5, 70),
        "Accel": (24, 12, 1, 0.01, -8, 8), "Id": (40, 3, 0, 1, 0, 7), "Bad": (43, 2, 0, 1, 0, 3),
        "Invalid": (45, 1, 0, 1, 0, 1), "NoStamp": (46, 1, 0, 1, 0, 1)}),
    "Trajectory": (0x21, 100, "HOST", {
        "Points": (0, 6, 1, 1, -20, 31), "Spacing": (6, 8, 1, 0.01, -1, 1.27),
        "Speed": (14, 9, 1, 0.1, -10, 20), "Offset": (23, 8, 1, 0.05, -6.4, 6.35),
        "Heading": (31, 8, 1, 0.025, -3.2, 3.175), "Curvature": (39, 8, 1, 0.002, -0.256, 0.254),
        "Shape": (47, 3, 0, 1, 0, 7), "Id": (50, 2, 0, 1, 0, 2)}),
    "Reference": (0x22, 100, "HOST", {
        "A": (0, 8, 1, 0.001, -0.128, 0.127), "B": (8, 8, 1, 0.01, -1.28, 1.27),
        "C": (16, 8, 1, 0.05, -6.4, 6.35), "XMax": (24, 8, 1, 0.2, -25.6, 25.4),
        "V0": (32, 8, 1, 0.1, -5, 12.7), "V1": (40, 8, 1, 0.1, -5, 12.7), "Horizon": (48, 5, 1, 1, -10, 15)}),
    "Approved": (0x30, 10, "SI", {
        "Decision": (0, 2, 0, 1, 0, 3), "Fault": (2, 6, 0, 1, 0, 63), "Sequence": (8, 16, 0, 1, 0, 65535),
        "Steer": (24, 12, 1, 0.001, -2, 2), "Velocity": (36, 10, 0, 0.1, 0, 102),
        "Accel": (46, 10, 1, 0.02, -10, 10), "NotFinite": (56, 1, 0, 1, 0, 1)}),
    "Never": (0x31, 10, "SI", {"NotFinite": (0, 1, 0, 1, 0, 1), "HoldForever": (1, 1, 0, 1, 0, 1),
                         "BlindNormal": (2, 1, 0, 1, 0, 1)}),
}
DECISIONS = ["Normal", "SiStop", "Hold", "None"]


def dbc():
    out = ['VERSION "1.0"', "", "NS_ :", "", "BS_:", "", "BU_: HOST SI", ""]
    for name, (i, _, sender, signals) in MESSAGES.items():
        other = "SI" if sender == "HOST" else "HOST"
        out.append(f"BO_ {i} {name}: 8 {sender}")
        for s, (start, size, signed, factor, low, high) in signals.items():
            out.append(f' SG_ {s} : {start}|{size}@1{"-" if signed else "+"} ({factor},0) [{low}|{high}] "" {other}')
        out.append("")
    out += ['BA_DEF_ BO_  "GenMsgCycleTime" INT 0 10000;', 'BA_DEF_DEF_  "GenMsgCycleTime" 0;']
    out += [f'BA_ "GenMsgCycleTime" BO_ {i} {c};' for i, c, _, _ in MESSAGES.values()]
    out.append("VAL_ 48 Decision " + " ".join(f'{i} "{d}"' for i, d in enumerate(DECISIONS)) + " ;")
    return "\n".join(out) + "\n"


def inputs(*names):
    v = []
    for m in names:
        v += [{"name": f"{m}.{s}", "causality": "input", "type": "Float64"} for s in MESSAGES[m][3]]
        v.append({"name": f"{m}.rx_age", "causality": "input", "type": "Float64"})
    return v


def var(name, type_="Float64", causality="local", **more):
    return {"name": name, "causality": causality, "type": type_, **more}


VP_SUPERVISE = """\
now += 10.0;
tick = fmod(now, 150.0) == 0.0;
stop_event = false;
/* Feedback that is no number is ignored: its watchdog owns the stop. */
if (Steering.rx_age == 0.0 && Steering.Bad == 0.0) { t_steer = now; reported = Steering.Angle; }
if (Odometry.rx_age == 0.0 && Odometry.Bad == 0.0) { t_odom = now; speed = Odometry.Speed; }
if (Acceleration.rx_age == 0.0 && Acceleration.Bad == 0.0) { t_accel = now; }
if (OperationMode.rx_age == 0.0) { t_mode = now; }

/* One message of VisionPilot: who sent it, from which cycle and camera frame. */
if (Command.rx_age == 0.0) {
    int id = (int)Command.Id;
    if (id == 5) { p_session += 1.0; p_cycle = 1.0; retired = (int)((unsigned)retired << 1); }
    else if (id == 3) { p_cycle -= 1.0; }
    else if (id != 1) { p_cycle += 1.0; }
    if (id == 4) { p_stamp -= 100.0; }
    else if (id != 1 && id != 2) { p_stamp += 100.0; }
    double session = id == 6 ? p_session - 1.0 : p_session;
    /* A cycle without a usable plan is a miss, no fault: its loss is for the watchdog. */
    if (Command.Invalid == 0.0 && Command.NoStamp == 0.0) {
        bool regress = id == 7;
        bool same = false;
        if (!regress && has_command) {
            /* Sessions are names, not numbers in order: one that was replaced is out. */
            if (session != a_session && ((unsigned)retired >> (int)(p_session - session)) & 1u) { regress = true; }
            else if (session == a_session && p_cycle <= a_cycle) {
                if (p_cycle == a_cycle && p_stamp == a_stamp) { same = true; } else { regress = true; }
            }
            else if (p_stamp == a_stamp) { same = true; }
            else if (p_stamp < a_stamp) { regress = true; }
        }
        bool out_of_range = Command.Bad != 0.0 || lround(fabs(Command.Steer) * 1000.0) > 600
            || Command.Speed < 0.0 || lround(Command.Speed * 10.0) > 600
            || lround(fabs(Command.Accel) * 100.0) > 600;
        if (regress || (!same && out_of_range)) { stop_event = true; }
        else if (!same) {
            if (has_command && session != a_session) { 
                if (p_session - a_session < 32.0) { retired = (int)((unsigned)retired | 1u << (int)(p_session - a_session)); } }
            has_command = true;
            a_session = session; a_cycle = p_cycle; a_stamp = p_stamp;
            c_steer = Command.Steer; c_speed = Command.Speed; c_accel = Command.Accel;
            t_command = now;
        }
    }
}
if (stop_event) {
    pressed = -1.0;  /* a fault after the press: the press did not answer it */
    if (!latched) {
        latched = true; fault += 1;
        t_latch = now;
        v_latch = t_odom >= 0.0 && now - t_odom <= 400.0 ? speed : 0.0;
    }
}
if (Reenable.rx_age == 0.0 && Reenable.Press != 0.0) { pressed = now; }
if (Heartbeat.rx_age == 0.0) { t_beat = now; }

if (tick) {
    bool s_odom = t_odom >= 0.0 && now - t_odom >= 400.0;
    bool s_accel = t_accel >= 0.0 && now - t_accel >= 400.0;
    bool s_steer = t_steer >= 0.0 && now - t_steer >= 500.0;
    bool s_beat = t_beat >= 0.0 && now - t_beat >= 500.0;
    bool s_command = t_command >= 0.0 && now - t_command >= 1000.0;
    bool stale = s_odom || s_accel || s_steer || s_beat || s_command;
    bool seen = t_odom >= 0.0 && t_accel >= 0.0 && t_steer >= 0.0 && t_mode >= 0.0;
    if (stale && !latched) {
        latched = true; fault += 1; pressed = -1.0;
        t_latch = now;
        v_latch = !s_odom && t_odom >= 0.0 ? speed : 0.0;
    }
    /* A source that became stale after the press: the press did not answer that. */
    if (latched && ((s_odom && t_odom + 400.0 > pressed) || (s_accel && t_accel + 400.0 > pressed)
        || (s_steer && t_steer + 500.0 > pressed) || (s_beat && t_beat + 500.0 > pressed)
        || (s_command && t_command + 1000.0 > pressed))) { pressed = -1.0; }
    if (pressed >= 0.0 && now - pressed >= 5000.0) { pressed = -1.0; }
    if (latched && pressed >= 0.0 && !stale && seen && has_command) { latched = false; pressed = -1.0; }
    Approved.Sequence += 1.0;
    Approved.Fault = latched ? fault & 63 : 0;
    if (!latched && has_command && seen) {
        decision = 0;
        held = true;
        held_steer = c_steer;
        Approved.Steer = c_steer;
        Approved.Velocity = c_speed;
        Approved.Accel = c_accel;
    } else {
        decision = latched ? 1 : 2;
        Approved.Steer = held ? held_steer : reported;
        if (v_latch > 60.0) { v_latch = 0.0; }
        Approved.Velocity = latched ? fmax(0.0, v_latch - 1.5 * (now - t_latch) / 1000.0) : 0.0;
        Approved.Accel = -1.5;
    }
}"""


def chart(name, description, variables, during, states, transitions):
    boxes = [{"id": "Supervise", "x": 30, "y": 40, "w": 900, "h": 420, "initial": states[0][0], "during": during}]
    for k, (s, entry) in enumerate(states):
        boxes.append({"id": s, "parent": "Supervise", "x": 80 + 290 * k, "y": 220, "w": 180, "h": 80, "entry": entry})
    return {"name": name, "description": description, "step": 0.01, "initial": "Supervise",
            "variables": variables, "states": boxes,
            "transitions": [{"from": a, "to": b, "guard": g} for a, b, g in transitions]}


def vp():
    d = [{"name": n, "value": i} for i, n in enumerate(DECISIONS)]
    numbers = {"t_steer": -1.0, "t_odom": -1.0, "t_accel": -1.0, "t_mode": -1.0, "t_beat": -1.0, "t_command": -1.0,
               "pressed": -1.0, "now": 0.0, "reported": 0.0, "p_session": 1.0, "p_cycle": 100.0, "p_stamp": 1.0e6,
               "a_session": 0.0, "a_cycle": 0.0, "a_stamp": 0.0, "c_steer": 0.0, "c_speed": 0.0, "c_accel": 0.0,
               "held_steer": 0.0, "speed": 0.0, "t_latch": 0.0, "v_latch": 0.0}
    variables = inputs("Steering", "Odometry", "Acceleration", "OperationMode", "Heartbeat", "Reenable", "Command")
    variables += [var("Approved.Decision", "Enumeration", "output", items=d, start="None"),
                  var("Approved.Fault", "Int32", "output")]
    variables += [var(f"Approved.{s}", causality="output") for s in ("Sequence", "Steer", "Velocity", "Accel", "NotFinite")]
    variables += [var(n, start=v) for n, v in numbers.items()]
    variables += [var(n, "Boolean") for n in ("tick", "stop_event", "has_command", "latched", "held")]
    variables += [var("fault", "Int32"), var("retired", "Int32"), var("decision", "Int32", start=3)]
    names = ["Hold", "Normal", "SiStop"]
    number = {"Hold": 2, "Normal": 0, "SiStop": 1}
    states = [("Boot", "Approved.Decision = Approved_Decision_None;")]
    states += [(n, f"Approved.Decision = Approved_Decision_{n};") for n in names]
    ways = [("Boot", n) for n in names if n != "Normal"] + [("Boot", "Normal"), ("Hold", "Normal"), ("Hold", "SiStop"),
            ("Normal", "SiStop"), ("SiStop", "Normal")]
    return chart("SafetyIslandVp", "VP_CONTROL as vp_si_control_contract.rst has it", variables, VP_SUPERVISE, states,
                 [(a, b, f"decision == {number[b]}") for a, b in ways])


def follower(source):
    names = ["Steering", "Odometry", "Acceleration", "OperationMode", "Reenable", source]
    variables = inputs(*names) + [var(f"Never.{s}", causality="output") for s in ("NotFinite", "HoldForever", "BlindNormal")]
    # Somewhere to go for the search: the corners of the inputs.
    if source == "Trajectory":
        corners = [(f"Shape{k}", f"Trajectory.Shape == {k}") for k in range(1, 8)]
        corners += [("Few", "Trajectory.Points < -15"), ("Close", "Trajectory.Spacing < -0.95"),
                    ("Backwards", "Trajectory.Speed < -5.5"), ("Far", "fabs(Trajectory.Offset) > 3.0"),
                    ("Across", "fabs(Trajectory.Heading) > 1.5"), ("Bent", "fabs(Trajectory.Curvature) > 0.2")]
    else:
        corners = [("Short", "Reference.XMax < -22.0"), ("Bent", "fabs(Reference.A) > 0.1"),
                   ("Across", "fabs(Reference.B) > 1.0"), ("Far", "fabs(Reference.C) > 3.0"),
                   ("Stop", "Reference.V1 <= -5.0"), ("NoHorizon", "Reference.Horizon < -8.0")]
    corners += [("OldSpeed", "Odometry.Bad != 0.0"), ("OldSteer", "Steering.Bad != 0.0"),
                ("Moved", "fabs(Odometry.X) > 20.0"), ("Turned", "fabs(Odometry.Yaw) > 1.5"),
                ("Fast", "Odometry.Speed > 30.0"), ("Reversing", "Odometry.Speed < -1.0"),
                ("Disabled", "OperationMode.Disabled != 0.0")]
    during = f"if ({source}.rx_age < 0.3) {{ elapsed_ok = true; }}"
    variables.append(var("elapsed_ok", "Boolean"))
    states = [("Usual", "")] + [(n, "") for n, _ in corners]
    ways = [("Usual", n, g) for n, g in corners] + [(n, "Usual", f"!({g})") for n, g in corners]
    return chart(f"SafetyIsland{source}", "What SI_CONTROL must never do", variables, during, states, ways)


def system(name, arguments, model, tolerance=None):
    compare = {"reference": {"model": model}}
    if tolerance:
        compare["tolerance"] = tolerance
    return {"description": name,
            "buses": {"can0": {"url": f"mem://{model.split('.')[0]}", "codec": "dbc:safety_island.dbc"}},
            "ecus": {"SI": {"command": ["build/si_sil", *arguments], "node": "SI", "timeout": 20.0}},
            "compare": {"SI": compare}}


def main():
    (HERE / "safety_island.dbc").write_text(dbc())
    files = {"vp.chart.json": vp(), "trajectory.chart.json": follower("Trajectory"),
             "reference.chart.json": follower("Reference"),
             "vp.json": system("VP_CONTROL against its specification", ["vp", "vp"], "vp.chart.json",
                               {"Approved.Steer": 0.0011, "Approved.Velocity": 0.11, "Approved.Accel": 0.021}),
             "trajectory.json": system("SI_CONTROL with Autoware's trajectory", ["si", "autoware"], "trajectory.chart.json"),
             "reference.json": system("SI_CONTROL with VisionPilot's reference", ["si", "vp"], "reference.chart.json")}
    for name in ("vp", "trajectory", "reference"):  # the same with ASan and UBSan
        san = json.loads(json.dumps(files[f"{name}.json"]))
        san["ecus"]["SI"]["command"][0] = "build-san/si_sil"
        files[f"{name}-san.json"] = san
    for name, content in files.items():
        (HERE / name).write_text(json.dumps(content, indent=2) + "\n")


if __name__ == "__main__":
    main()
