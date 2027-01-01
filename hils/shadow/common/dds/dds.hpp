// SPDX-License-Identifier: Apache-2.0
// Stands in for actuation_module/include/common/dds/dds.hpp in the SIL build.
// Node, Timer, Clock and the whole Controller are the real sources; only the
// DDS entities are replaced. Samples come from, and go to, sil_main.cpp.
#ifndef COMMON__DDS_HPP_
#define COMMON__DDS_HPP_

#include <dds/dds.h>

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "common/logger/logger.hpp"
using namespace common::logger;

template<typename T>
using callback_subscriber = void (*)(const T * msg, void * arg);

namespace sil
{
void next_step();                       // ends the step, waits for the next, fills inbox
void published(const std::string & topic, const void * sample);
inline std::map<std::string, std::shared_ptr<void>> inbox;  // KEEP_LAST 1, as the real readers
}  // namespace sil

template<typename MessageT>
class Publisher
{
public:
  explicit Publisher(std::string topic) : topic_(std::move(topic)) {}
  bool publish(const MessageT & m) {sil::published(topic_, &m); return true;}

private:
  std::string topic_;
};

class DDS
{
public:
  explicit DDS(const std::string &) {}

  template<typename MessageT>
  std::shared_ptr<Publisher<MessageT>> create_publisher_dds(
    const std::string & topic, const dds_topic_descriptor_t *)
  {
    return std::make_shared<Publisher<MessageT>>(topic);
  }

  template<typename T>
  std::shared_ptr<int> create_subscription_dds(
    const std::string & topic, const dds_topic_descriptor_t *, callback_subscriber<T> callback,
    void * arg, dds_durability_kind_t = DDS_DURABILITY_VOLATILE)
  {
    subscriptions_.push_back([ = ]() {
        const auto it = sil::inbox.find(topic);
        if (it == sil::inbox.end()) {return;}
        const auto sample = it->second;
        sil::inbox.erase(it);
        T msg = *static_cast<const T *>(sample.get());
        callback(&msg, arg);
      });
    return std::make_shared<int>(0);
  }

  void execute_subscriptions()
  {
    sil::next_step();
    for (auto & s : subscriptions_) {s();}
    after_callbacks();
  }
  bool has_subscriptions() {return !subscriptions_.empty();}

private:
  static void after_callbacks();
  std::vector<std::function<void()>> subscriptions_;
};

#endif  // COMMON__DDS_HPP_
