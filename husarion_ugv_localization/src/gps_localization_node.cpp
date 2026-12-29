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

#include "husarion_ugv_localization/gps_localization_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>

#include <tf2/exceptions.hpp>

namespace husarion_ugv_localization
{

namespace
{
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kUnusedVariance = 1e6;
constexpr double kMaxFixPeriodS = 1.0;
constexpr std::chrono::seconds kFlushPeriod{10};
// The three service calls took 3 s on Lynx under load.
constexpr std::chrono::seconds kSetPoseTimeout{10};
constexpr std::chrono::seconds kGlobalFilterActiveTimeout{1};

const char * StateName(HeadingState state)
{
  switch (state) {
    case HeadingState::kWaitingForFix:
      return "waiting for GPS fix";
    case HeadingState::kAligning:
      return "aligning heading, drive the robot";
    case HeadingState::kSettingPose:
      return "setting the global filter pose";
    case HeadingState::kAligned:
      return "aligned";
  }
  return "unknown";
}

double YawOf(const geometry_msgs::msg::Quaternion & q)
{
  return YawFromQuaternion(q.x, q.y, q.z, q.w);
}
}  // namespace

GpsLocalizationNode::GpsLocalizationNode(const rclcpp::NodeOptions & options)
: Node("gps_localization", options), diagnostic_updater_(this)
{
  using std::placeholders::_1;
  using std::placeholders::_2;

  param_listener_ =
    std::make_shared<gps_localization::ParamListener>(get_node_parameters_interface());
  params_ = param_listener_->get_params();

  aligner_ = std::make_unique<HeadingAligner>(AlignmentParams{
    params_.max_residual_m, params_.max_window_s, params_.max_yaw_stddev_deg * kDegToRad,
    params_.min_baseline_m});

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  aligned_pub_ = create_publisher<std_msgs::msg::Bool>(
    "localization/heading_aligned", rclcpp::QoS(1).transient_local().reliable());
  aligned_pub_->publish(std_msgs::msg::Bool().set__data(false));
  gps_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odometry/gps", 10);
  filtered_gps_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("gps/filtered", 10);

  set_pose_client_ =
    create_client<robot_localization::srv::SetPose>("localization_global/set_pose");
  enable_client_ = create_client<std_srvs::srv::Empty>("localization_global/enable");
  reset_client_ = create_client<std_srvs::srv::Empty>("localization_global/reset");
  from_ll_srv_ = create_service<robot_localization::srv::FromLL>(
    "fromLL", std::bind(&GpsLocalizationNode::FromLL, this, _1, _2));
  to_ll_srv_ = create_service<robot_localization::srv::ToLL>(
    "toLL", std::bind(&GpsLocalizationNode::ToLL, this, _1, _2));

  local_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "odometry/filtered", 10, std::bind(&GpsLocalizationNode::LocalOdomCallback, this, _1));
  global_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "odometry/global", 10, std::bind(&GpsLocalizationNode::GlobalOdomCallback, this, _1));
  stationary_sub_ = create_subscription<std_msgs::msg::Bool>(
    "localization/stationary", rclcpp::QoS(1).transient_local().reliable(),
    [this](const std_msgs::msg::Bool::SharedPtr msg) { stationary_ = msg->data; });
  fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
    "gps/fix", rclcpp::SensorDataQoS(), std::bind(&GpsLocalizationNode::FixCallback, this, _1));

  flush_timer_ = create_wall_timer(
    kFlushPeriod, std::bind(&GpsLocalizationNode::FlushDisabledGlobalFilter, this));

  diagnostic_updater_.setHardwareID("none");
  diagnostic_updater_.add("GPS heading", this, &GpsLocalizationNode::DiagnoseHeading);

  RCLCPP_INFO(get_logger(), "Initialized successfully.");
}

void GpsLocalizationNode::LocalOdomCallback(const nav_msgs::msg::Odometry::SharedPtr odom)
{
  last_local_odom_ = *odom;
}

void GpsLocalizationNode::GlobalOdomCallback(const nav_msgs::msg::Odometry::SharedPtr odom)
{
  last_global_odom_time_ = std::chrono::steady_clock::now();
  global_yaw_ = YawOf(odom->pose.pose.orientation);
  if (state_ != HeadingState::kAligned || !geo_frame_ || !geo_frame_->Anchored()) {
    return;
  }

  const rclcpp::Time stamp(odom->header.stamp);
  if ((stamp - last_filtered_gps_stamp_).seconds() < params_.filtered_gps_period_s) {
    return;
  }
  last_filtered_gps_stamp_ = stamp;

  sensor_msgs::msg::NavSatFix fix;
  fix.header.stamp = odom->header.stamp;
  fix.header.frame_id = params_.base_link_frame;
  fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
  fix.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
  geo_frame_->ToLatLon(
    Point2{odom->pose.pose.position.x, odom->pose.pose.position.y}, fix.latitude, fix.longitude);
  fix.altitude = 0.0;
  fix.position_covariance[0] = odom->pose.covariance[0];
  fix.position_covariance[4] = odom->pose.covariance[7];
  fix.position_covariance[8] = kUnusedVariance;
  fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
  filtered_gps_pub_->publish(fix);
}

void GpsLocalizationNode::FixCallback(const sensor_msgs::msg::NavSatFix::SharedPtr fix)
{
  if (fix->status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
    return;
  }
  const double gps_variance = std::max(fix->position_covariance[0], fix->position_covariance[4]);
  if (
    !std::isfinite(fix->latitude) || !std::isfinite(fix->longitude) ||
    !(gps_variance <= params_.max_fix_stddev_m * params_.max_fix_stddev_m)) {
    return;
  }

  if (!geo_frame_) {
    geo_frame_ = std::make_unique<GeoMapFrame>(fix->latitude, fix->longitude);
  }

  switch (state_) {
    case HeadingState::kAligned:
      // At rest GPS noise only drags the pose (and, through the filter's correlations, the heading)
      // around; on Lynx a garage fix drifted 35 m while reporting a 2-4 m stddev.
      if (params_.hold_gps_while_stationary && stationary_) {
        break;
      }
      PublishGpsOdometry(*fix, gps_variance);
      break;
    case HeadingState::kWaitingForFix:
    case HeadingState::kAligning:
      AlignFromFix(*fix, gps_variance);
      break;
    case HeadingState::kSettingPose:
      break;
  }
}

void GpsLocalizationNode::AlignFromFix(const sensor_msgs::msg::NavSatFix & fix, double gps_variance)
{
  if (!last_local_odom_) {
    return;
  }
  state_ = HeadingState::kAligning;

  const auto lever_arm = LeverArm(fix.header.frame_id).value_or(Point2{0.0, 0.0});
  const auto & pose = last_local_odom_->pose.pose;
  const Point2 lever_odom = RotateLeverArm(lever_arm, YawOf(pose.orientation));
  aligner_->AddSample(AlignmentSample{
    rclcpp::Time(fix.header.stamp).seconds(), geo_frame_->ToEnu(fix.latitude, fix.longitude),
    Point2{pose.position.x + lever_odom.x, pose.position.y + lever_odom.y},
    std::sqrt(gps_variance)});

  last_result_ = aligner_->Fit();
  if (last_result_.accepted) {
    SetGlobalPose(last_result_, gps_variance, fix);
  }
}

void GpsLocalizationNode::SetGlobalPose(
  const AlignmentResult & result, double gps_variance, const sensor_msgs::msg::NavSatFix & fix)
{
  if (!set_pose_client_->service_is_ready() || !enable_client_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Global filter services are not available yet.");
    return;
  }

  const auto & odom_pose = last_local_odom_->pose.pose;
  const Point2 anchor{odom_pose.position.x, odom_pose.position.y};
  const double enu_yaw = NormalizeAngle(YawOf(odom_pose.orientation) + result.rotation);
  const auto lever_arm = LeverArm(fix.header.frame_id).value_or(Point2{0.0, 0.0});
  const Point2 lever_map = RotateLeverArm(lever_arm, enu_yaw);
  geo_frame_->Anchor(
    Point2{anchor.x + lever_map.x, anchor.y + lever_map.y}, fix.latitude, fix.longitude);

  alignment_ = GlobalAlignment{
    result.rotation, anchor, gps_variance, result.rotation_stddev * result.rotation_stddev};

  state_ = HeadingState::kSettingPose;
  set_pose_timeout_timer_ = create_wall_timer(
    kSetPoseTimeout, std::bind(&GpsLocalizationNode::AbandonAlignment, this));
  RCLCPP_INFO(
    get_logger(),
    "Heading aligned from %.1f m of travel: ENU yaw %.1f deg (stddev %.2f deg, residual %.2f m).",
    result.baseline, enu_yaw * kRadToDeg, result.rotation_stddev * kRadToDeg, result.residual_rms);

  set_pose_client_->async_send_request(
    std::make_shared<robot_localization::srv::SetPose::Request>(
      robot_localization::srv::SetPose::Request().set__pose(CurrentGlobalPose())),
    [this](rclcpp::Client<robot_localization::srv::SetPose>::SharedFuture) {
      EnableGlobalFilter();
    });
}

void GpsLocalizationNode::FlushDisabledGlobalFilter()
{
  // A disabled ekf_node still queues every measurement and never drains the queue, ~33 MB/min on
  // Lynx, which exhausted the RAM within an hour indoors. reset clears the queue with a one-line
  // log (set_pose dumped the whole pose, ~10 MB/h of journal) and keeps static TF; the filter has
  // no state to lose before alignment.
  if (
    (state_ != HeadingState::kWaitingForFix && state_ != HeadingState::kAligning) ||
    !reset_client_->service_is_ready()) {
    return;
  }
  // An abandoned alignment can leave the filter enabled. It drains its queue then, and a reset
  // would move its pose to the origin.
  if (
    last_global_odom_time_ &&
    std::chrono::steady_clock::now() - *last_global_odom_time_ < kGlobalFilterActiveTimeout) {
    return;
  }
  reset_client_->async_send_request(
    std::make_shared<std_srvs::srv::Empty::Request>(),
    [](rclcpp::Client<std_srvs::srv::Empty>::SharedFuture) {});
}

geometry_msgs::msg::PoseWithCovarianceStamped GpsLocalizationNode::CurrentGlobalPose()
{
  const auto & odom_pose = last_local_odom_->pose.pose;
  const Pose2 map_pose = LocalToMap(
    Pose2{odom_pose.position.x, odom_pose.position.y, YawOf(odom_pose.orientation)},
    alignment_->anchor, alignment_->rotation);
  global_yaw_ = map_pose.yaw;

  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.stamp = now();
  pose.header.frame_id = params_.map_frame;
  pose.pose.pose.position.x = map_pose.x;
  pose.pose.pose.position.y = map_pose.y;
  pose.pose.pose.orientation.z = std::sin(map_pose.yaw / 2.0);
  pose.pose.pose.orientation.w = std::cos(map_pose.yaw / 2.0);
  pose.pose.covariance[0] = alignment_->position_variance;
  pose.pose.covariance[7] = alignment_->position_variance;
  pose.pose.covariance[14] = 1e-6;
  pose.pose.covariance[21] = 1e-6;
  pose.pose.covariance[28] = 1e-6;
  pose.pose.covariance[35] = alignment_->yaw_variance;
  return pose;
}

void GpsLocalizationNode::EnableGlobalFilter()
{
  enable_client_->async_send_request(
    std::make_shared<std_srvs::srv::Empty::Request>(),
    [this](rclcpp::Client<std_srvs::srv::Empty>::SharedFuture) {
      // robot_localization integrates no input while disabled, so a turn between the first set_pose
      // and enable was lost (44 deg on Lynx, 3 s under load). Set the pose again from the current
      // local odometry now that the filter integrates.
      set_pose_client_->async_send_request(
        std::make_shared<robot_localization::srv::SetPose::Request>(
          robot_localization::srv::SetPose::Request().set__pose(CurrentGlobalPose())),
        [this](rclcpp::Client<robot_localization::srv::SetPose>::SharedFuture) {
          FinishAlignment();
          RCLCPP_INFO(get_logger(), "Global filter enabled.");
        });
    });
}

void GpsLocalizationNode::AbandonAlignment()
{
  set_pose_timeout_timer_->cancel();
  // Drops the callbacks too, so a late reply cannot continue this attempt or complete a newer one.
  set_pose_client_->prune_pending_requests();
  enable_client_->prune_pending_requests();
  state_ = HeadingState::kAligning;
  RCLCPP_WARN(
    get_logger(), "The global filter did not answer within %ld s, aligning again.",
    static_cast<long>(kSetPoseTimeout.count()));
}

void GpsLocalizationNode::FinishAlignment()
{
  set_pose_timeout_timer_->cancel();
  state_ = HeadingState::kAligned;
  aligned_pub_->publish(std_msgs::msg::Bool().set__data(true));
}

void GpsLocalizationNode::PublishGpsOdometry(
  const sensor_msgs::msg::NavSatFix & fix, double gps_variance)
{
  const auto lever_arm = LeverArm(fix.header.frame_id).value_or(Point2{0.0, 0.0});
  const Point2 antenna = geo_frame_->ToMap(fix.latitude, fix.longitude);
  const Point2 lever_map = RotateLeverArm(lever_arm, global_yaw_.value_or(0.0));

  nav_msgs::msg::Odometry odom;
  odom.header.stamp = fix.header.stamp;
  odom.header.frame_id = params_.map_frame;
  odom.child_frame_id = params_.base_link_frame;
  odom.pose.pose.position.x = antenna.x - lever_map.x;
  odom.pose.pose.position.y = antenna.y - lever_map.y;
  odom.pose.pose.orientation.w = 1.0;
  const double stamp = rclcpp::Time(fix.header.stamp).seconds();
  const double period = last_gps_odom_stamp_ ? stamp - *last_gps_odom_stamp_ : 0.0;
  last_gps_odom_stamp_ = stamp;
  // The gap after a hold or outage is not the fix period; weighting that one fix higher would make
  // the pose jump when the robot starts to move.
  const double variance = CorrelatedFixVariance(
    gps_variance, params_.gps_correlation_time_s,
    period > 0.0 ? std::min(period, kMaxFixPeriodS) : kMaxFixPeriodS);
  odom.pose.covariance[0] = variance;
  odom.pose.covariance[7] = variance;
  for (const int i : {14, 21, 28, 35}) {
    odom.pose.covariance[i] = kUnusedVariance;
  }
  gps_odom_pub_->publish(odom);
}

std::optional<Point2> GpsLocalizationNode::LeverArm(const std::string & fix_frame)
{
  const std::string base_link = params_.base_link_frame;
  if (fix_frame.empty() || fix_frame == base_link) {
    return Point2{0.0, 0.0};
  }
  if (lever_arm_) {
    return lever_arm_;
  }
  try {
    const auto t = tf_buffer_->lookupTransform(base_link, fix_frame, tf2::TimePointZero);
    lever_arm_ = Point2{t.transform.translation.x, t.transform.translation.y};
    RCLCPP_INFO(
      get_logger(), "GPS antenna lever arm in %s: x %.3f m, y %.3f m.", base_link.c_str(),
      lever_arm_->x, lever_arm_->y);
    return lever_arm_;
  } catch (const tf2::TransformException &) {
    // Stock robots have no antenna link in the URDF, so this is expected; keep retrying quietly
    // in case the transform is published later.
    RCLCPP_WARN_ONCE(
      get_logger(),
      "No transform %s -> %s, assuming the GPS antenna is at the robot origin. Add the antenna "
      "to the robot description to correct for its offset.",
      base_link.c_str(), fix_frame.c_str());
    return std::nullopt;
  }
}

void GpsLocalizationNode::FromLL(
  const robot_localization::srv::FromLL::Request::SharedPtr request,
  robot_localization::srv::FromLL::Response::SharedPtr response)
{
  if (!geo_frame_ || !geo_frame_->Anchored()) {
    RCLCPP_WARN(get_logger(), "fromLL called before the GPS heading is aligned.");
    response->map_point.x = response->map_point.y = std::numeric_limits<double>::quiet_NaN();
    return;
  }
  const Point2 p = geo_frame_->ToMap(request->ll_point.latitude, request->ll_point.longitude);
  response->map_point.x = p.x;
  response->map_point.y = p.y;
}

void GpsLocalizationNode::ToLL(
  const robot_localization::srv::ToLL::Request::SharedPtr request,
  robot_localization::srv::ToLL::Response::SharedPtr response)
{
  if (!geo_frame_ || !geo_frame_->Anchored()) {
    RCLCPP_WARN(get_logger(), "toLL called before the GPS heading is aligned.");
    response->ll_point.latitude = response->ll_point.longitude =
      std::numeric_limits<double>::quiet_NaN();
    return;
  }
  geo_frame_->ToLatLon(
    Point2{request->map_point.x, request->map_point.y}, response->ll_point.latitude,
    response->ll_point.longitude);
}

void GpsLocalizationNode::DiagnoseHeading(diagnostic_updater::DiagnosticStatusWrapper & status)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  const auto level = state_ == HeadingState::kAligned ? DiagnosticStatus::OK
                                                      : DiagnosticStatus::WARN;
  status.summary(level, StateName(state_));
  status.add("samples", aligner_->Size());
  status.add("baseline_m", last_result_.baseline);
  status.add("residual_rms_m", last_result_.residual_rms);
  status.add("yaw_stddev_deg", last_result_.rotation_stddev * kRadToDeg);
}

}  // namespace husarion_ugv_localization
