// Copyright 2026 Husarion S.A.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef HUSARION_UGV_DIAGNOSTICS_HUSARION_UGV_DIAGNOSTICS_CMD_VEL_SOURCE_MONITOR_NODE_HPP_
#define HUSARION_UGV_DIAGNOSTICS_HUSARION_UGV_DIAGNOSTICS_CMD_VEL_SOURCE_MONITOR_NODE_HPP_

#include <memory>
#include <string>
#include <vector>

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "husarion_ugv_diagnostics/cmd_vel_source_monitor_parameters.hpp"
#include "husarion_ugv_diagnostics/cmd_vel_source_tracker.hpp"

namespace husarion_ugv_diagnostics
{

// Warns on /diagnostics when one twist_mux_controller input has several publishers and one of them
// sends motion, e.g. a gamepad sending zeros and Cockpit driving, both on manual/cmd_vel.
class CmdVelSourceMonitorNode : public rclcpp::Node
{
public:
  explicit CmdVelSourceMonitorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  static std::string GidToString(const uint8_t * data, std::size_t size);
  static bool IsMoving(const geometry_msgs::msg::Twist & twist);

private:
  void CheckSources(diagnostic_updater::DiagnosticStatusWrapper & status);
  std::string PublisherName(const std::string & topic, const std::string & gid);

  std::shared_ptr<cmd_vel_source_monitor::ParamListener> param_listener_;
  cmd_vel_source_monitor::Params params_;
  CmdVelSourceTracker tracker_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr> subscriptions_;
  diagnostic_updater::Updater diagnostic_updater_;
};

}  // namespace husarion_ugv_diagnostics

#endif  // HUSARION_UGV_DIAGNOSTICS_HUSARION_UGV_DIAGNOSTICS_CMD_VEL_SOURCE_MONITOR_NODE_HPP_
