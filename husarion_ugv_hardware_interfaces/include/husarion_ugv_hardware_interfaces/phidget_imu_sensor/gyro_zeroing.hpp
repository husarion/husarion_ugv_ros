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

#ifndef HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_PHIDGET_IMU_SENSOR_GYRO_ZEROING_HPP_
#define HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_PHIDGET_IMU_SENSOR_GYRO_ZEROING_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <limits>

namespace husarion_ugv_hardware_interfaces
{

/**
 * @brief Decides when to zero the gyroscope and whether the zeroing worked.
 *
 * The board averages its own rate while zeroing and never reports that it is done, so moving the
 * robot in that time leaves a constant offset. This class waits for a standstill, asks for the
 * zeroing, gives the board time to finish and then checks what the gyroscope reads at rest.
 *
 * Not thread-safe.
 */
class GyroZeroing
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;
  using Vector = std::array<double, 3>;

  enum class State { WAITING_FOR_STANDSTILL, ZERO_REQUIRED, SETTLING, CHECKING, SUCCEEDED, FAILED };

  static constexpr std::chrono::milliseconds kWindow{500};
  // The 2 s that libphidget22 averages on the boards it zeroes itself, plus a margin.
  static constexpr std::chrono::milliseconds kSettleTime{2500};
  static constexpr std::size_t kMinWindowSamples = 10;
  static constexpr int kMaxAttempts = 3;
  // Largest spread of one axis within a window that still counts as a standstill [rad/s].
  static constexpr double kMaxSpread = 0.02;
  // A larger steady rate is a turning robot, not an offset [rad/s].
  static constexpr double kMaxInitialOffset = 0.3;
  // Largest mean rate at rest accepted after zeroing [rad/s].
  static constexpr double kMaxOffset = 0.005;

  void Reset();

  /// @param rate Angular rate [rad/s].
  void Update(const Vector & rate, const TimePoint now);

  /// Call right after asking the board to zero, in the ZERO_REQUIRED state.
  void ZeroRequested(const TimePoint now);

  State GetState() const { return state_; }
  bool IsFinished() const { return state_ == State::SUCCEEDED || state_ == State::FAILED; }

  /// Mean rate at rest from the last full window, NaN before the first one [rad/s].
  const Vector & GetOffset() const { return offset_; }

  /// Spread of the noisiest axis in the last window, also one ended by motion [rad/s].
  double GetSpread() const { return spread_; }

private:
  /// @return True once a full window without motion has been collected.
  bool UpdateWindow(const Vector & rate, const TimePoint now);
  bool IsOffsetBelow(const double limit) const;

  State state_ = State::WAITING_FOR_STANDSTILL;
  int attempts_ = 0;
  TimePoint zero_time_;

  std::size_t window_samples_ = 0;
  TimePoint window_start_;
  Vector window_min_{};
  Vector window_max_{};
  Vector window_sum_{};

  static constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  Vector offset_{kNan, kNan, kNan};
  double spread_ = kNan;
};

}  // namespace husarion_ugv_hardware_interfaces

#endif  // HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_PHIDGET_IMU_SENSOR_GYRO_ZEROING_HPP_
