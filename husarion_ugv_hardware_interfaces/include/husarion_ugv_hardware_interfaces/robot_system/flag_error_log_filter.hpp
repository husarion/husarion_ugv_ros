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

#ifndef HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_ROBOT_SYSTEM_FLAG_ERROR_LOG_FILTER_HPP_
#define HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_ROBOT_SYSTEM_FLAG_ERROR_LOG_FILTER_HPP_

#include <chrono>
#include <string>

namespace husarion_ugv_hardware_interfaces
{

/**
 * @brief Decides when the error flags of a motor controller are worth a log line.
 *
 * A change is logged once, clearing included, and an unchanged error only every kRepeatPeriod.
 * Flags that flicker log at most one error and one clearing every kMinPeriod.
 */
class FlagErrorLogFilter
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  static constexpr std::chrono::seconds kMinPeriod{1};
  static constexpr std::chrono::seconds kRepeatPeriod{60};

  /**
   * @param flags Description of the set error flags, empty when there are none
   */
  bool ShouldLog(const std::string & flags, const TimePoint now)
  {
    const bool changed = flags != logged_flags_;
    if (!changed && flags.empty()) {
      return false;
    }
    if (error_logged_ && now - last_error_time_ < (changed ? kMinPeriod : kRepeatPeriod)) {
      return false;
    }
    logged_flags_ = flags;
    // Clearing does not count, or it would hide a short error that follows it.
    if (!flags.empty()) {
      error_logged_ = true;
      last_error_time_ = now;
    }
    return true;
  }

private:
  bool error_logged_ = false;
  std::string logged_flags_;
  TimePoint last_error_time_;
};

}  // namespace husarion_ugv_hardware_interfaces

#endif  // HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_ROBOT_SYSTEM_FLAG_ERROR_LOG_FILTER_HPP_
