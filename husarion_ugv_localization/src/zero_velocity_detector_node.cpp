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

#include "husarion_ugv_localization/zero_velocity_detector_node.hpp"

#include <chrono>
#include <functional>
#include <memory>

namespace husarion_ugv_localization
{

ZeroVelocityDetectorNode::ZeroVelocityDetectorNode(const rclcpp::NodeOptions & options)
: Node("zero_velocity_detector", options)
{
  using std::placeholders::_1;

  param_listener_ =
    std::make_shared<zero_velocity_detector::ParamListener>(get_node_parameters_interface());
  params_ = param_listener_->get_params();

  detector_ = std::make_unique<StationaryDetector>(StationaryParams{
    params_.max_linear_velocity, params_.max_angular_velocity, params_.max_gyro_rate,
    params_.hold_time_s, params_.data_timeout_s});

  zero_velocity_pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
    "localization/zero_velocity", 10);
  stationary_pub_ = create_publisher<std_msgs::msg::Bool>(
    "localization/stationary", rclcpp::QoS(1).transient_local().reliable());

  wheel_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "odometry/wheels", 10, std::bind(&ZeroVelocityDetectorNode::WheelOdomCallback, this, _1));
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "imu/data", rclcpp::SensorDataQoS(),
    std::bind(&ZeroVelocityDetectorNode::ImuCallback, this, _1));

  timer_ = rclcpp::create_timer(
    this, get_clock(), std::chrono::duration<double>(1.0 / params_.publish_rate),
    std::bind(&ZeroVelocityDetectorNode::TimerCallback, this));

  RCLCPP_INFO(get_logger(), "Initialized successfully.");
}

void ZeroVelocityDetectorNode::WheelOdomCallback(const nav_msgs::msg::Odometry::SharedPtr odom)
{
  detector_->AddWheelTwist(
    rclcpp::Time(odom->header.stamp).seconds(), odom->twist.twist.linear.x,
    odom->twist.twist.angular.z);
}

void ZeroVelocityDetectorNode::ImuCallback(const sensor_msgs::msg::Imu::SharedPtr imu)
{
  // sensor_msgs/Imu: covariance[0] == -1 marks the angular velocity as unavailable.
  if (imu->angular_velocity_covariance[0] == -1.0) {
    return;
  }
  detector_->AddGyro(rclcpp::Time(imu->header.stamp).seconds(), imu->angular_velocity.z);
}

void ZeroVelocityDetectorNode::TimerCallback()
{
  const auto stamp = now();
  const bool stationary = detector_->IsStationary(stamp.seconds());

  if (!stationary_ || *stationary_ != stationary) {
    stationary_ = stationary;
    stationary_pub_->publish(std_msgs::msg::Bool().set__data(stationary));
  }
  if (!stationary) {
    return;
  }
  if (zero_velocity_pub_->get_subscription_count() == 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 60000,
      "Nothing subscribes to localization/zero_velocity. Add twist0 to the EKF configuration, "
      "otherwise the heading drifts with the gyro bias while the robot stands.");
  }

  geometry_msgs::msg::TwistWithCovarianceStamped zero;
  zero.header.stamp = stamp;
  zero.header.frame_id = params_.tf_prefix.empty()
                           ? params_.base_link_frame
                           : params_.tf_prefix + "/" + params_.base_link_frame;
  for (const std::size_t i : {0, 7, 14, 21, 28, 35}) {
    zero.twist.covariance[i] = params_.zero_velocity_variance;
  }
  zero_velocity_pub_->publish(zero);
}

}  // namespace husarion_ugv_localization
