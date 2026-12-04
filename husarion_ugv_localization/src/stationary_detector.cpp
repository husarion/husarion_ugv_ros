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

#include "husarion_ugv_localization/stationary_detector.hpp"

#include <algorithm>
#include <cmath>

namespace husarion_ugv_localization
{

StationaryDetector::StationaryDetector(const StationaryParams & params) : params_(params) {}

void StationaryDetector::Reset()
{
  first_wheel_stamp_ = kNever;
  last_wheel_stamp_ = kNever;
  first_gyro_stamp_ = kNever;
  last_gyro_stamp_ = kNever;
  last_motion_stamp_ = kNever;
  gyro_window_.clear();
  gyro_window_sum_ = 0.0;
}

void StationaryDetector::AddWheelTwist(
  double stamp, double linear_velocity, double angular_velocity)
{
  // Time jumped back (simulation or bag restart): history from the old timeline is meaningless.
  if (stamp < last_wheel_stamp_ - params_.data_timeout) {
    Reset();
  }
  if (!std::isfinite(first_wheel_stamp_)) {
    first_wheel_stamp_ = stamp;
  }
  last_wheel_stamp_ = std::max(last_wheel_stamp_, stamp);
  if (
    !(std::abs(linear_velocity) <= params_.max_linear_velocity) ||
    !(std::abs(angular_velocity) <= params_.max_angular_velocity)) {
    last_motion_stamp_ = std::max(last_motion_stamp_, stamp);
  }
}

void StationaryDetector::AddGyro(double stamp, double angular_velocity_z)
{
  if (stamp < last_gyro_stamp_ - params_.data_timeout) {
    Reset();
  }
  if (!std::isfinite(first_gyro_stamp_)) {
    first_gyro_stamp_ = stamp;
  }
  last_gyro_stamp_ = std::max(last_gyro_stamp_, stamp);

  if (!std::isfinite(angular_velocity_z)) {
    last_motion_stamp_ = std::max(last_motion_stamp_, stamp);
    return;
  }
  gyro_window_.emplace_back(stamp, angular_velocity_z);
  gyro_window_sum_ += angular_velocity_z;
  while (!gyro_window_.empty() && gyro_window_.front().first < stamp - params_.hold_time) {
    gyro_window_sum_ -= gyro_window_.front().second;
    gyro_window_.pop_front();
  }

  const double mean_rate = gyro_window_sum_ / static_cast<double>(gyro_window_.size());
  if (std::abs(mean_rate) > params_.max_gyro_rate) {
    last_motion_stamp_ = std::max(last_motion_stamp_, stamp);
  }
}

bool StationaryDetector::IsStationary(double now) const
{
  if (
    std::abs(now - last_wheel_stamp_) > params_.data_timeout ||
    std::abs(now - last_gyro_stamp_) > params_.data_timeout) {
    return false;
  }
  const double still_since = std::max({last_motion_stamp_, first_wheel_stamp_, first_gyro_stamp_});
  return now - still_since >= params_.hold_time;
}

}  // namespace husarion_ugv_localization
