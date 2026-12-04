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

#ifndef HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_STATIONARY_DETECTOR_HPP_
#define HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_STATIONARY_DETECTOR_HPP_

#include <deque>
#include <limits>
#include <utility>

namespace husarion_ugv_localization
{

struct StationaryParams
{
  double max_linear_velocity;
  double max_angular_velocity;
  double max_gyro_rate;
  double hold_time;
  double data_timeout;
};

// The robot counts as stationary only when the wheels have stood still and the gyro, averaged
// over hold_time to suppress vibration, has stayed below max_gyro_rate for the whole hold_time.
// The gyro gate keeps a robot that is pushed or rotated with locked wheels from being clamped.
class StationaryDetector
{
public:
  explicit StationaryDetector(const StationaryParams & params);

  void AddWheelTwist(double stamp, double linear_velocity, double angular_velocity);
  void AddGyro(double stamp, double angular_velocity_z);
  bool IsStationary(double now) const;

private:
  void Reset();

  static constexpr double kNever = -std::numeric_limits<double>::infinity();

  StationaryParams params_;
  double first_wheel_stamp_ = kNever;
  double last_wheel_stamp_ = kNever;
  double first_gyro_stamp_ = kNever;
  double last_gyro_stamp_ = kNever;
  double last_motion_stamp_ = kNever;
  std::deque<std::pair<double, double>> gyro_window_;
  double gyro_window_sum_ = 0.0;
};

}  // namespace husarion_ugv_localization

#endif  // HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_STATIONARY_DETECTOR_HPP_
