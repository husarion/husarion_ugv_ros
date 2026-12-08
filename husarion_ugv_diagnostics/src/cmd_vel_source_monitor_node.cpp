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

#include "husarion_ugv_diagnostics/cmd_vel_source_monitor_node.hpp"

#include <cmath>
#include <cstdio>
#include <string>

namespace husarion_ugv_diagnostics
{

CmdVelSourceMonitorNode::CmdVelSourceMonitorNode(const rclcpp::NodeOptions & options)
: Node("cmd_vel_source_monitor", options),
  param_listener_(
    std::make_shared<cmd_vel_source_monitor::ParamListener>(get_node_parameters_interface())),
  params_(param_listener_->get_params()),
  tracker_(params_.window_s),
  diagnostic_updater_(this)
{
  for (const auto & topic : params_.topics) {
    subscriptions_.push_back(create_subscription<geometry_msgs::msg::TwistStamped>(
      topic, 10,
      [this, topic](
        const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg,
        const rclcpp::MessageInfo & info) {
        const auto & gid = info.get_rmw_message_info().publisher_gid;
        tracker_.Add(
          topic, GidToString(gid.data, sizeof(gid.data)), now().seconds(), IsMoving(msg->twist));
      }));
  }

  diagnostic_updater_.setHardwareID("none");
  diagnostic_updater_.add("cmd_vel sources", this, &CmdVelSourceMonitorNode::CheckSources);

  RCLCPP_INFO(get_logger(), "Initialized successfully.");
}

std::string CmdVelSourceMonitorNode::GidToString(const uint8_t * data, std::size_t size)
{
  std::string out;
  char byte[3];
  for (std::size_t i = 0; i < size; ++i) {
    std::snprintf(byte, sizeof(byte), "%02x", data[i]);
    out += byte;
  }
  return out;
}

bool CmdVelSourceMonitorNode::IsMoving(const geometry_msgs::msg::Twist & twist)
{
  constexpr double kEps = 1e-6;
  return std::abs(twist.linear.x) > kEps || std::abs(twist.linear.y) > kEps ||
         std::abs(twist.linear.z) > kEps || std::abs(twist.angular.x) > kEps ||
         std::abs(twist.angular.y) > kEps || std::abs(twist.angular.z) > kEps;
}

std::string CmdVelSourceMonitorNode::PublisherName(
  const std::string & topic, const std::string & gid)
{
  for (const auto & info :
       get_publishers_info_by_topic(get_node_topics_interface()->resolve_topic_name(topic))) {
    const auto & endpoint_gid = info.endpoint_gid();
    if (GidToString(endpoint_gid.data(), endpoint_gid.size()) == gid) {
      const auto & ns = info.node_namespace();
      return (ns == "/" ? "/" : ns + "/") + info.node_name();
    }
  }
  return "unknown publisher";
}

void CmdVelSourceMonitorNode::CheckSources(diagnostic_updater::DiagnosticStatusWrapper & status)
{
  const auto conflicts = tracker_.Conflicts(now().seconds());
  if (conflicts.empty()) {
    status.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "One source per velocity input.");
    return;
  }

  std::string message;
  for (const auto & conflict : conflicts) {
    std::string sources;
    for (const auto & publisher : conflict.publishers) {
      const auto name = PublisherName(conflict.topic, publisher.publisher);
      const std::string what = publisher.moving ? "motion" : "zeros only";
      sources += (sources.empty() ? "" : ", ") + name + " (" + what + ")";
    }
    status.add(conflict.topic, sources);
    message += (message.empty() ? "" : " ") + conflict.topic + ": " + sources + ".";
  }
  status.summary(
    diagnostic_msgs::msg::DiagnosticStatus::WARN,
    "Several sources publish on one velocity input; their commands interleave.");
  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), 10000,
    "Several sources publish on one velocity input and their commands interleave. %s",
    message.c_str());
}

}  // namespace husarion_ugv_diagnostics
