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

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <thread>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <robot_localization/srv/set_pose.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/empty.hpp>

#include "husarion_ugv_localization/gps_localization_node.hpp"

using robot_localization::srv::SetPose;
using std::chrono::milliseconds;
using std::chrono::seconds;
using std_srvs::srv::Empty;

// Stands in for the global EKF, with replies the test can hold back.
class TestGpsLocalizationNode : public testing::Test
{
protected:
  TestGpsLocalizationNode()
  {
    node_ = std::make_shared<husarion_ugv_localization::GpsLocalizationNode>();
    peer_ = std::make_shared<rclcpp::Node>("fake_global_filter");

    odom_pub_ = peer_->create_publisher<nav_msgs::msg::Odometry>("odometry/filtered", 10);
    fix_pub_ = peer_->create_publisher<sensor_msgs::msg::NavSatFix>(
      "gps/fix", rclcpp::SensorDataQoS());
    aligned_sub_ = peer_->create_subscription<std_msgs::msg::Bool>(
      "localization/heading_aligned", rclcpp::QoS(1).transient_local().reliable(),
      [this](const std_msgs::msg::Bool::SharedPtr msg) { aligned_ = msg->data; });

    set_pose_srv_ = peer_->create_service<SetPose>(
      "localization_global/set_pose",
      [this](
        const std::shared_ptr<rclcpp::Service<SetPose>> service,
        const std::shared_ptr<rmw_request_id_t> id, const SetPose::Request::SharedPtr) {
        ++set_pose_requests_;
        last_set_pose_id_ = id;
        if (set_pose_requests_ <= answered_set_poses_) {
          SetPose::Response response;
          service->send_response(*id, response);
        }
      });
    enable_srv_ = peer_->create_service<Empty>(
      "localization_global/enable",
      [this](const Empty::Request::SharedPtr, Empty::Response::SharedPtr) { ++enable_requests_; });
    reset_srv_ = peer_->create_service<Empty>(
      "localization_global/reset",
      [this](const Empty::Request::SharedPtr, Empty::Response::SharedPtr) { ++reset_requests_; });
    global_odom_pub_ = peer_->create_publisher<nav_msgs::msg::Odometry>("odometry/global", 10);

    executor_.add_node(node_);
    executor_.add_node(peer_);
  }

  // Drives north-east at 1 m per fix until the condition holds.
  bool DriveUntil(const std::function<bool()> & condition, const milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!condition() && std::chrono::steady_clock::now() < deadline) {
      travelled_ += 1.0;
      const auto stamp = peer_->now();

      nav_msgs::msg::Odometry odom;
      odom.header.stamp = stamp;
      odom.pose.pose.position.x = travelled_;
      odom.pose.pose.orientation.w = 1.0;
      odom_pub_->publish(odom);
      Spin(milliseconds(10));

      sensor_msgs::msg::NavSatFix fix;
      fix.header.stamp = stamp;
      fix.header.frame_id = "base_link";
      fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
      constexpr double kMetersPerDegree = 111320.0;
      constexpr double kLatitude = 50.0;
      const double offset = travelled_ * M_SQRT1_2 / kMetersPerDegree;
      fix.latitude = kLatitude + offset;
      fix.longitude = 20.0 + offset / std::cos(kLatitude * M_PI / 180.0);
      fix.position_covariance[0] = fix.position_covariance[4] = 0.01;
      fix_pub_->publish(fix);
      Spin(milliseconds(40));
    }
    return condition();
  }

  void Spin(const milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some();
      std::this_thread::sleep_for(milliseconds(1));
    }
  }

  std::shared_ptr<husarion_ugv_localization::GpsLocalizationNode> node_;
  rclcpp::Node::SharedPtr peer_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fix_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr aligned_sub_;
  rclcpp::Service<SetPose>::SharedPtr set_pose_srv_;
  rclcpp::Service<Empty>::SharedPtr enable_srv_;
  rclcpp::Service<Empty>::SharedPtr reset_srv_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr global_odom_pub_;

  double travelled_ = 0.0;
  int answered_set_poses_ = std::numeric_limits<int>::max();
  bool aligned_ = false;
  int set_pose_requests_ = 0;
  int enable_requests_ = 0;
  int reset_requests_ = 0;
  std::shared_ptr<rmw_request_id_t> last_set_pose_id_;
};

TEST_F(TestGpsLocalizationNode, AlignsWhenTheFilterAnswers)
{
  EXPECT_TRUE(DriveUntil([this] { return aligned_; }, seconds(10)));
  EXPECT_EQ(set_pose_requests_, 2);
  EXPECT_EQ(enable_requests_, 1);
}

TEST_F(TestGpsLocalizationNode, AlignsAgainAfterAnUnansweredRequest)
{
  answered_set_poses_ = 0;
  ASSERT_TRUE(DriveUntil([this] { return set_pose_requests_ == 1; }, seconds(10)));
  const auto abandoned_id = last_set_pose_id_;

  ASSERT_TRUE(DriveUntil([this] { return set_pose_requests_ == 2; }, seconds(20)));
  EXPECT_FALSE(aligned_);

  SetPose::Response response;
  set_pose_srv_->send_response(*abandoned_id, response);
  Spin(milliseconds(500));
  EXPECT_EQ(enable_requests_, 0);
  EXPECT_FALSE(aligned_);

  answered_set_poses_ = std::numeric_limits<int>::max();
  set_pose_srv_->send_response(*last_set_pose_id_, response);
  EXPECT_TRUE(DriveUntil([this] { return aligned_; }, seconds(5)));
  EXPECT_EQ(enable_requests_, 1);
}

TEST_F(TestGpsLocalizationNode, DoesNotResetAnEnabledFilterAfterAnAbandonedAlignment)
{
  answered_set_poses_ = 1;
  ASSERT_TRUE(DriveUntil([this] { return set_pose_requests_ == 2; }, seconds(9)));
  ASSERT_EQ(enable_requests_, 1);

  // No more fixes, so the node stays unaligned across the 10 s timeout and the next flush.
  const auto spin_as_enabled_filter = [this](const seconds duration) {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      global_odom_pub_->publish(nav_msgs::msg::Odometry());
      Spin(milliseconds(50));
    }
  };
  spin_as_enabled_filter(seconds(21));
  EXPECT_EQ(reset_requests_, 0);
  EXPECT_FALSE(aligned_);

  // A restarted filter is disabled and silent, so its queue has to be flushed again.
  Spin(seconds(12));
  EXPECT_GE(reset_requests_, 1);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
