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

#ifndef HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_GPS_LOCALIZATION_NODE_HPP_
#define HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_GPS_LOCALIZATION_NODE_HPP_

#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <robot_localization/srv/from_ll.hpp>
#include <robot_localization/srv/set_pose.hpp>
#include <robot_localization/srv/to_ll.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/empty.hpp>

#include "husarion_ugv_localization/geo_map_frame.hpp"
#include "husarion_ugv_localization/gps_localization_parameters.hpp"
#include "husarion_ugv_localization/heading_alignment.hpp"

namespace husarion_ugv_localization
{

enum class HeadingState { kWaitingForFix, kAligning, kSettingPose, kAligned };

// Replaces navsat_transform: converts fixes into the ENU-aligned map frame using the yaw from
// odometry/global, so it needs no map TF and works whether or not map -> odom is published.
class GpsLocalizationNode : public rclcpp::Node
{
public:
  explicit GpsLocalizationNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void FixCallback(const sensor_msgs::msg::NavSatFix::SharedPtr fix);
  void LocalOdomCallback(const nav_msgs::msg::Odometry::SharedPtr odom);
  void GlobalOdomCallback(const nav_msgs::msg::Odometry::SharedPtr odom);
  void AlignFromFix(const sensor_msgs::msg::NavSatFix & fix, double gps_variance);
  void PublishGpsOdometry(const sensor_msgs::msg::NavSatFix & fix, double gps_variance);
  void SetGlobalPose(
    const AlignmentResult & result, double gps_variance, const sensor_msgs::msg::NavSatFix & fix);
  geometry_msgs::msg::PoseWithCovarianceStamped CurrentGlobalPose();
  void EnableGlobalFilter();
  void AbandonAlignment();
  void FlushDisabledGlobalFilter();
  void FinishAlignment();
  void FromLL(
    const robot_localization::srv::FromLL::Request::SharedPtr request,
    robot_localization::srv::FromLL::Response::SharedPtr response);
  void ToLL(
    const robot_localization::srv::ToLL::Request::SharedPtr request,
    robot_localization::srv::ToLL::Response::SharedPtr response);
  void DiagnoseHeading(diagnostic_updater::DiagnosticStatusWrapper & status);
  std::optional<Point2> LeverArm(const std::string & fix_frame);

  std::shared_ptr<gps_localization::ParamListener> param_listener_;
  gps_localization::Params params_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr local_odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr global_odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stationary_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr gps_odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr filtered_gps_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr aligned_pub_;
  rclcpp::Client<robot_localization::srv::SetPose>::SharedPtr set_pose_client_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr enable_client_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr reset_client_;
  rclcpp::Service<robot_localization::srv::FromLL>::SharedPtr from_ll_srv_;
  rclcpp::Service<robot_localization::srv::ToLL>::SharedPtr to_ll_srv_;
  rclcpp::TimerBase::SharedPtr flush_timer_;
  rclcpp::TimerBase::SharedPtr set_pose_timeout_timer_;
  diagnostic_updater::Updater diagnostic_updater_;

  std::unique_ptr<HeadingAligner> aligner_;
  std::unique_ptr<GeoMapFrame> geo_frame_;
  std::optional<nav_msgs::msg::Odometry> last_local_odom_;
  std::optional<double> global_yaw_;
  std::optional<std::chrono::steady_clock::time_point> last_global_odom_time_;
  std::optional<double> last_gps_odom_stamp_;
  std::optional<Point2> lever_arm_;
  rclcpp::Time last_filtered_gps_stamp_{0, 0, RCL_ROS_TIME};
  AlignmentResult last_result_{};
  struct GlobalAlignment
  {
    double rotation;
    Point2 anchor;
    double position_variance;
    double yaw_variance;
  };
  std::optional<GlobalAlignment> alignment_;
  bool stationary_ = false;
  HeadingState state_{HeadingState::kWaitingForFix};
};

}  // namespace husarion_ugv_localization

#endif  // HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_GPS_LOCALIZATION_NODE_HPP_
