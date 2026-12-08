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

#ifndef HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_ZERO_VELOCITY_DETECTOR_NODE_HPP_
#define HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_ZERO_VELOCITY_DETECTOR_NODE_HPP_

#include <memory>
#include <optional>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>

#include "husarion_ugv_localization/stationary_detector.hpp"
#include "husarion_ugv_localization/zero_velocity_detector_parameters.hpp"

namespace husarion_ugv_localization
{

// Zero-velocity update: while the robot stands still, feeds the filters a zero twist with a
// small variance so they stop integrating the gyro bias into the heading.
class ZeroVelocityDetectorNode : public rclcpp::Node
{
public:
  explicit ZeroVelocityDetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void WheelOdomCallback(const nav_msgs::msg::Odometry::SharedPtr odom);
  void ImuCallback(const sensor_msgs::msg::Imu::SharedPtr imu);
  void TimerCallback();

  std::shared_ptr<zero_velocity_detector::ParamListener> param_listener_;
  zero_velocity_detector::Params params_;
  std::unique_ptr<StationaryDetector> detector_;
  std::optional<bool> stationary_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr zero_velocity_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stationary_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace husarion_ugv_localization

#endif  // HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_ZERO_VELOCITY_DETECTOR_NODE_HPP_
