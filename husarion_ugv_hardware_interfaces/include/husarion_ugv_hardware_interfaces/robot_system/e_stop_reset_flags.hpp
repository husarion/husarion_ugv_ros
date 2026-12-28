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

#ifndef HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_ROBOT_SYSTEM_E_STOP_RESET_FLAGS_HPP_
#define HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_ROBOT_SYSTEM_E_STOP_RESET_FLAGS_HPP_

#include <cstddef>
#include <string>

namespace husarion_ugv_hardware_interfaces
{

struct EStopResetDecision
{
  bool allowed = true;
  // Why the reset was refused, empty when it is allowed.
  std::string reason;
};

/**
 * @brief Decides whether the software e-stop reset may go on, from a directory of files the host
 * writes.
 *
 * With an empty directory there is no check. A file named estop-reset-inhibit refuses the reset,
 * and its first line is the reason given to the caller. Without it, and with require_allow_file,
 * the reset needs a file named estop-reset-allowed, so a host that never wrote the directory keeps
 * the e-stop latched. A file that cannot be checked or read refuses the reset too.
 *
 * The files are checked on every call, they change while the driver runs.
 */
EStopResetDecision CheckEStopResetFlags(const std::string & flags_dir, bool require_allow_file);

/**
 * @brief Makes the reason line of an inhibit file safe to pass on: drops control characters
 * and invalid UTF-8, trims spaces and cuts it to kMaxEStopResetReasonLength bytes without splitting
 * a UTF-8 character.
 */
std::string SanitizeEStopResetReason(const std::string & line);

constexpr const char * kEStopResetInhibitFile = "estop-reset-inhibit";
constexpr const char * kEStopResetAllowedFile = "estop-reset-allowed";
constexpr std::size_t kMaxEStopResetReasonLength = 200;

}  // namespace husarion_ugv_hardware_interfaces

#endif  // HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_ROBOT_SYSTEM_E_STOP_RESET_FLAGS_HPP_
