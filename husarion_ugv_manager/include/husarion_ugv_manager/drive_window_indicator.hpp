// Copyright 2026 Husarion sp. z o.o.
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

#ifndef HUSARION_UGV_MANAGER_HUSARION_UGV_MANAGER_DRIVE_WINDOW_INDICATOR_HPP_
#define HUSARION_UGV_MANAGER_HUSARION_UGV_MANAGER_DRIVE_WINDOW_INDICATOR_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

namespace husarion_ugv_manager
{

/**
 * @brief Decides when the lights manager shows the UVP_DRIVE_WINDOW countdown.
 *
 * Follows the drive window of the hardware e-stop guard from what the lights manager sees: while
 * the battery protection reports a UVP trip in STOP mode with its reactions on, a release of the
 * e-stop opens a window of drive_window_s, and the e-stop latches again when it ends. A release
 * inside a window that is still open keeps its end, as in the guard. The countdown shows while the
 * window is open and the e-stop released.
 *
 * The window lives only in this object: a lights manager that restarts during a window shows no
 * countdown until the next release.
 */
class DriveWindowIndicator
{
public:
  // BatteryProtection STATE_UVP and MODE_STOP.
  static constexpr std::uint8_t kStateUvp = 3;
  static constexpr std::uint8_t kModeStop = 0;
  // The bounds the hardware e-stop guard applies to drive_window_s.
  static constexpr double kDefaultDriveWindowS = 60.0;
  static constexpr double kMaxDriveWindowS = 300.0;
  // A lights config without the animation fails every request, so retries are spaced out.
  static constexpr std::int64_t kRetryDelayNs = 1'000'000'000;

  struct Command
  {
    bool show = false;
    double remaining_s = 0.0;
    double total_s = 0.0;
  };

  static double ClampDriveWindow(const float drive_window_s)
  {
    double window_s = drive_window_s;
    if (!std::isfinite(window_s) || window_s <= 0.0) {
      window_s = kDefaultDriveWindowS;
    }
    return std::min(window_s, kMaxDriveWindowS);
  }

  void SetProtection(
    const std::uint8_t state, const std::uint8_t mode, const bool reactions_enabled,
    const float drive_window_s, const std::uint32_t trip_id)
  {
    active_ = state == kStateUvp && mode == kModeStop && reactions_enabled;
    window_s_ = ClampDriveWindow(drive_window_s);
    if (!active_ || trip_id != trip_id_) {
      window_end_ns_.reset();
    }
    trip_id_ = trip_id;
  }

  void SetEStop(const bool latched, const std::int64_t now_ns)
  {
    const bool released = e_stop_latched_.value_or(false) && !latched;
    e_stop_latched_ = latched;
    if (!active_ || !released) {
      return;
    }
    if (!window_end_ns_.has_value() || now_ns >= window_end_ns_.value()) {
      window_end_ns_ = now_ns + static_cast<std::int64_t>(window_s_ * 1e9);
      total_s_ = window_s_;
    }
  }

  /**
   * @brief Returns a command when what the lights show has to change, and counts it as done.
   * Pass a command that failed to Resend().
   */
  std::optional<Command> Update(const std::int64_t now_ns)
  {
    const bool show = active_ && !e_stop_latched_.value_or(true) && window_end_ns_.has_value() &&
                      now_ns < window_end_ns_.value();
    if (show == shown_ || (retry_after_ns_.has_value() && now_ns < retry_after_ns_.value())) {
      return std::nullopt;
    }
    retry_after_ns_.reset();
    shown_ = show;

    Command command;
    command.show = show;
    command.total_s = total_s_;
    if (show) {
      command.remaining_s = static_cast<double>(window_end_ns_.value() - now_ns) / 1e9;
    }
    return command;
  }

  void Resend(const Command & failed, const std::int64_t now_ns)
  {
    if (shown_ == failed.show) {
      shown_ = !failed.show;
      retry_after_ns_ = now_ns + kRetryDelayNs;
    }
  }

private:
  bool active_ = false;
  double window_s_ = kDefaultDriveWindowS;
  double total_s_ = kDefaultDriveWindowS;
  std::uint32_t trip_id_ = 0;
  std::optional<bool> e_stop_latched_;
  std::optional<std::int64_t> window_end_ns_;
  bool shown_ = false;
  std::optional<std::int64_t> retry_after_ns_;
};

}  // namespace husarion_ugv_manager

#endif  // HUSARION_UGV_MANAGER_HUSARION_UGV_MANAGER_DRIVE_WINDOW_INDICATOR_HPP_
