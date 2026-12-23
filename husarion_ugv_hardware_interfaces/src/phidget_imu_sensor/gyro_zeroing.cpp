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

#include "husarion_ugv_hardware_interfaces/phidget_imu_sensor/gyro_zeroing.hpp"

#include <algorithm>
#include <cmath>

namespace husarion_ugv_hardware_interfaces
{

void GyroZeroing::Reset() { *this = GyroZeroing(); }

void GyroZeroing::Update(const Vector & rate, const TimePoint now)
{
  switch (state_) {
    case State::WAITING_FOR_STANDSTILL:
      if (UpdateWindow(rate, now)) {
        state_ = State::ZERO_REQUIRED;
      }
      return;

    case State::SETTLING:
      if (now - zero_time_ < kSettleTime) {
        return;
      }
      // libphidget22 reports exactly zero while it is zeroing; a live gyroscope always has noise.
      if (std::all_of(rate.begin(), rate.end(), [](const double r) { return r == 0.0; })) {
        return;
      }
      window_samples_ = 0;
      state_ = State::CHECKING;
      [[fallthrough]];

    case State::CHECKING:
      if (UpdateWindow(rate, now)) {
        const auto is_small = [](const double offset) { return std::abs(offset) < kMaxOffset; };
        if (std::all_of(offset_.begin(), offset_.end(), is_small)) {
          state_ = State::SUCCEEDED;
        } else {
          RetryOrFail();
        }
      } else if (window_samples_ == 0) {
        RetryOrFail();
      }
      return;

    default:
      return;
  }
}

void GyroZeroing::ZeroRequested(const TimePoint now)
{
  attempts_++;
  zero_time_ = now;
  state_ = State::SETTLING;
}

bool GyroZeroing::UpdateWindow(const Vector & rate, const TimePoint now)
{
  if (window_samples_ == 0) {
    window_start_ = now;
    window_min_ = rate;
    window_max_ = rate;
    window_sum_ = {};
  }

  window_samples_++;
  for (std::size_t i = 0; i < rate.size(); i++) {
    window_min_[i] = std::min(window_min_[i], rate[i]);
    window_max_[i] = std::max(window_max_[i], rate[i]);
    window_sum_[i] += rate[i];

    // Written so that a NaN counts as motion.
    if (!(window_max_[i] - window_min_[i] <= kMaxSpread) || !std::isfinite(rate[i])) {
      window_samples_ = 0;
      return false;
    }
  }

  if (now - window_start_ < kWindow || window_samples_ < kMinWindowSamples) {
    return false;
  }

  for (std::size_t i = 0; i < rate.size(); i++) {
    offset_[i] = window_sum_[i] / static_cast<double>(window_samples_);
  }
  window_samples_ = 0;
  return true;
}

void GyroZeroing::RetryOrFail()
{
  state_ = attempts_ < kMaxAttempts ? State::WAITING_FOR_STANDSTILL : State::FAILED;
  window_samples_ = 0;
}

}  // namespace husarion_ugv_hardware_interfaces
