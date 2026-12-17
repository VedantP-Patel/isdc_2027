// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef DRONE_COMMON__LIFECYCLE_HELPERS_HPP_
#define DRONE_COMMON__LIFECYCLE_HELPERS_HPP_

#include <chrono>
#include <memory>
#include <string>

#include "diagnostic_updater/diagnostic_updater.hpp"
#include "diagnostic_updater/update_functions.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace drone_common
{

/// Declare `auto_start` (default true) and trigger one-shot configure->activate on startup.
inline rclcpp::TimerBase::SharedPtr setupAutoStartLifecycle(
  rclcpp_lifecycle::LifecycleNode * node,
  bool default_auto_start = true)
{
  if (!node->has_parameter("auto_start")) {
    node->declare_parameter("auto_start", default_auto_start);
  }
  if (!node->get_parameter("auto_start").as_bool()) {
    return nullptr;
  }

  auto timer_holder = std::make_shared<rclcpp::TimerBase::SharedPtr>();
  *timer_holder = node->create_wall_timer(
    std::chrono::milliseconds(20),
    [node, timer_holder]() {
      if (*timer_holder) {
        (*timer_holder)->cancel();
      }
      const auto unconfigured = lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED;
      if (node->get_current_state().id() == unconfigured) {
        const auto cfg = node->configure();
        if (cfg.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
          node->activate();
        }
      }
    });
  return *timer_holder;
}

/// Lightweight wrapper bundling diagnostic_updater::Updater + FrequencyStatus for /diagnostics.
class FrequencyDiagnostic
{
public:
  template<typename NodeT>
  FrequencyDiagnostic(
    NodeT * node,
    const std::string & hw_id,
    const std::string & task_name,
    double min_hz,
    double max_hz)
  : updater_(node),
    min_hz_(min_hz),
    max_hz_(max_hz),
    freq_param_(diagnostic_updater::FrequencyStatusParam(&min_hz_, &max_hz_, 0.15, 5)),
    freq_status_(freq_param_, task_name)
  {
    updater_.setHardwareID(hw_id);
    updater_.add(freq_status_);
  }

  diagnostic_updater::Updater & updater() {return updater_;}
  void tick() {freq_status_.tick();}

private:
  diagnostic_updater::Updater updater_;
  double min_hz_;
  double max_hz_;
  diagnostic_updater::FrequencyStatusParam freq_param_;
  diagnostic_updater::FrequencyStatus freq_status_;
};

}  // namespace drone_common

#endif  // DRONE_COMMON__LIFECYCLE_HELPERS_HPP_
