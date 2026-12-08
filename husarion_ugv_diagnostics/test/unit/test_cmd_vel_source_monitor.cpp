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

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "husarion_ugv_diagnostics/cmd_vel_source_monitor_node.hpp"
#include "husarion_ugv_diagnostics/cmd_vel_source_tracker.hpp"

using husarion_ugv_diagnostics::CmdVelSourceTracker;

TEST(CmdVelSourceTracker, SinglePublisherIsFine)
{
  CmdVelSourceTracker tracker(1.0);
  tracker.Add("manual/cmd_vel", "pad", 0.0, true);
  tracker.Add("manual/cmd_vel", "pad", 0.5, false);
  EXPECT_TRUE(tracker.Conflicts(0.6).empty());
}

TEST(CmdVelSourceTracker, ZerosAndMotionOnOneInputConflict)
{
  CmdVelSourceTracker tracker(1.0);
  tracker.Add("manual/cmd_vel", "pad", 0.0, false);
  tracker.Add("manual/cmd_vel", "webui", 0.1, true);
  const auto conflicts = tracker.Conflicts(0.5);
  ASSERT_EQ(conflicts.size(), 1u);
  EXPECT_EQ(conflicts[0].topic, "manual/cmd_vel");
  ASSERT_EQ(conflicts[0].publishers.size(), 2u);
  EXPECT_FALSE(conflicts[0].publishers[0].moving);
  EXPECT_TRUE(conflicts[0].publishers[1].moving);
}

TEST(CmdVelSourceTracker, PublishersThatOnlySendZerosAreFine)
{
  CmdVelSourceTracker tracker(1.0);
  tracker.Add("manual/cmd_vel", "pad", 0.0, false);
  tracker.Add("manual/cmd_vel", "webui", 0.1, false);
  EXPECT_TRUE(tracker.Conflicts(0.5).empty());
}

TEST(CmdVelSourceTracker, DifferentInputsDoNotConflict)
{
  CmdVelSourceTracker tracker(1.0);
  tracker.Add("manual/cmd_vel", "pad", 0.0, false);
  tracker.Add("autonomous/cmd_vel", "nav2", 0.1, true);
  EXPECT_TRUE(tracker.Conflicts(0.5).empty());
}

TEST(CmdVelSourceTracker, SilentPublisherLeavesTheWindow)
{
  CmdVelSourceTracker tracker(1.0);
  tracker.Add("manual/cmd_vel", "pad", 0.0, false);
  tracker.Add("manual/cmd_vel", "webui", 1.5, true);
  EXPECT_TRUE(tracker.Conflicts(1.6).empty());
}

TEST(CmdVelSourceTracker, MotionOlderThanTheWindowCountsAsZeros)
{
  CmdVelSourceTracker tracker(1.0);
  tracker.Add("manual/cmd_vel", "webui", 0.0, true);
  tracker.Add("manual/cmd_vel", "webui", 1.5, false);
  tracker.Add("manual/cmd_vel", "pad", 1.5, false);
  EXPECT_TRUE(tracker.Conflicts(1.6).empty());
}

TEST(CmdVelSourceTracker, WindowLongerThanTheForgetTimeKeepsPublishers)
{
  CmdVelSourceTracker tracker(120.0);
  tracker.Add("manual/cmd_vel", "webui", 0.0, true);
  tracker.Add("manual/cmd_vel", "pad", 61.0, false);
  EXPECT_EQ(tracker.Conflicts(61.0).size(), 1u);
}

TEST(CmdVelSourceMonitorNode, IsMoving)
{
  geometry_msgs::msg::Twist twist;
  EXPECT_FALSE(husarion_ugv_diagnostics::CmdVelSourceMonitorNode::IsMoving(twist));
  twist.angular.z = 0.1;
  EXPECT_TRUE(husarion_ugv_diagnostics::CmdVelSourceMonitorNode::IsMoving(twist));
}

TEST(CmdVelSourceMonitorNode, WarnsWithPublisherNames)
{
  auto monitor = std::make_shared<husarion_ugv_diagnostics::CmdVelSourceMonitorNode>();
  auto pad = std::make_shared<rclcpp::Node>("fake_pad");
  auto webui = std::make_shared<rclcpp::Node>("fake_webui");
  auto listener = std::make_shared<rclcpp::Node>("listener");
  auto pad_pub = pad->create_publisher<geometry_msgs::msg::TwistStamped>("manual/cmd_vel", 10);
  auto webui_pub = webui->create_publisher<geometry_msgs::msg::TwistStamped>("manual/cmd_vel", 10);

  diagnostic_msgs::msg::DiagnosticStatus warning;
  auto sub = listener->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10, [&warning](const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
      for (const auto & status : msg->status) {
        if (
          status.name.find("cmd_vel sources") != std::string::npos &&
          status.level == diagnostic_msgs::msg::DiagnosticStatus::WARN) {
          warning = status;
        }
      }
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(monitor);
  executor.add_node(pad);
  executor.add_node(webui);
  executor.add_node(listener);
  geometry_msgs::msg::TwistStamped motion;
  motion.twist.linear.x = 0.5;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (warning.name.empty() && std::chrono::steady_clock::now() < deadline) {
    pad_pub->publish(geometry_msgs::msg::TwistStamped());
    webui_pub->publish(motion);
    executor.spin_some(std::chrono::milliseconds(50));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  ASSERT_FALSE(warning.name.empty());
  ASSERT_EQ(warning.values.size(), 1u);
  EXPECT_EQ(warning.values[0].key, "manual/cmd_vel");
  EXPECT_NE(warning.values[0].value.find("/fake_pad (zeros only)"), std::string::npos);
  EXPECT_NE(warning.values[0].value.find("/fake_webui (motion)"), std::string::npos);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
