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

#include "husarion_ugv_hardware_interfaces/robot_system/uvp_e_stop_guard.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <utility>

namespace husarion_ugv_hardware_interfaces
{

std::int64_t UvpEStopGuard::DriveWindowNs(const float drive_window_s)
{
  double window_s = drive_window_s;
  if (!std::isfinite(window_s) || window_s <= 0.0) {
    window_s = kDefaultDriveWindowS;
  }
  return static_cast<std::int64_t>(std::min(window_s, kMaxDriveWindowS) * 1e9);
}

std::uint8_t UvpEStopGuard::DriveWindows(const std::uint8_t drive_windows)
{
  if (drive_windows == 0) {
    return kDefaultDriveWindows;
  }
  return std::min(drive_windows, kMaxDriveWindows);
}

void UvpEStopGuard::Update(
  const UvpProtectionInput & input, const bool e_stop_latched, const std::int64_t now_ns,
  const std::function<bool()> & trigger_e_stop)
{
  const bool uvp = input.received && input.state == UvpProtectionInput::kStateUvp;
  const bool active = uvp && input.reactions_enabled && input.mode == UvpProtectionInput::kModeStop;
  active_.store(active);
  windows_allowed_.store(DriveWindows(input.drive_windows));

  if (!active) {
    window_end_ns_value_.reset();
    window_end_ns_.store(0);
    window_end_trigger_pending_ = false;
    exhausted_trigger_pending_ = false;
    e_stop_latched_before_ = e_stop_latched;
    // A cleared protection makes the next trip a new one, whatever its id. So do reactions that
    // were off and come back on during a trip.
    if (input.received) {
      handled_trip_.reset();
    }
    return;
  }

  // Acting on the state, not on its edge: a driver that starts while the battery driver already
  // reports a latched trip stops the robot all the same.
  const auto trip = std::make_pair(input.trip_id, input.trip_stamp_ns);
  if (handled_trip_ != trip) {
    window_end_ns_value_.reset();
    window_end_ns_.store(0);
    window_end_trigger_pending_ = false;
    exhausted_trigger_pending_ = false;
    windows_used_.store(0);
    if (Trigger(trigger_e_stop)) {
      handled_trip_ = trip;
      handled_trip_id_.store(input.trip_id);
      e_stop_latched_before_ = true;
    }
    return;
  }

  // Whatever released the e-stop opens the window. A release inside an open window keeps its end,
  // so latching and releasing again cannot stretch it.
  if (e_stop_latched_before_ && !e_stop_latched && !window_end_ns_value_.has_value()) {
    if (windows_used_.load() < DriveWindows(input.drive_windows)) {
      window_end_ns_value_ = now_ns + DriveWindowNs(input.drive_window_s);
      window_end_ns_.store(window_end_ns_value_.value());
      windows_used_++;
    } else {
      exhausted_trigger_pending_ = true;
    }
  }
  e_stop_latched_before_ = e_stop_latched;

  if (exhausted_trigger_pending_) {
    // Same read-back caution as at the window end: retried until a trigger goes through.
    if (Trigger(trigger_e_stop)) {
      exhausted_trigger_pending_ = false;
      e_stop_latched_before_ = true;
    }
    return;
  }

  if (window_end_ns_value_.has_value() && now_ns >= window_end_ns_value_.value()) {
    if (e_stop_latched && !window_end_trigger_pending_) {
      // Latched by something else before the window ended: nothing left to do.
      window_end_ns_value_.reset();
      window_end_ns_.store(0);
    } else if (Trigger(trigger_e_stop)) {
      window_end_ns_value_.reset();
      window_end_ns_.store(0);
      window_end_trigger_pending_ = false;
      e_stop_latched_before_ = true;
    } else {
      window_end_trigger_pending_ = true;
    }
  }
}

bool UvpEStopGuard::Trigger(const std::function<bool()> & trigger_e_stop)
{
  if (!trigger_e_stop()) {
    return false;
  }
  trigger_count_++;
  return true;
}

}  // namespace husarion_ugv_hardware_interfaces
