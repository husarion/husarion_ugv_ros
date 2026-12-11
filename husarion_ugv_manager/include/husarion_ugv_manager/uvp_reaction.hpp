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

#ifndef HUSARION_UGV_MANAGER_HUSARION_UGV_MANAGER_UVP_REACTION_HPP_
#define HUSARION_UGV_MANAGER_HUSARION_UGV_MANAGER_UVP_REACTION_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <utility>

namespace husarion_ugv_manager
{

struct UvpReactionInput
{
  bool received = false;
  std::uint8_t state = 0;
  std::uint8_t mode = 0;
  bool reactions_enabled = false;
  float stop_timeout_min = 5.0f;
  float drive_window_s = 300.0f;
  std::uint8_t drive_windows = 1;
  bool aux_off_at_trip = false;
  float shutdown_hosts_timeout_s = 10.0f;
  std::uint32_t trip_id = 0;
  std::int64_t trip_stamp_ns = 0;
  // Since the trip or the end of the last charge after it, as the battery driver counts it. NaN
  // when unknown.
  double seconds_without_charging = 0.0;
  // Debounced by the battery driver.
  bool charging = false;
  // Not debounced.
  bool charger_connected = false;
  double sample_age_s = 0.0;
  // From hardware/e_stop: whether a state arrived, and how many latched -> released changes so far.
  bool e_stop_received = false;
  std::uint64_t e_stop_releases = 0;

  static constexpr std::uint8_t kStateUvp = 3;
  static constexpr std::uint8_t kModeStop = 0;
  static constexpr std::uint8_t kModeShutdown = 1;
};

struct UvpReactionActions
{
  bool aux_off = false;
  bool shutdown = false;
  std::string reason;
};

/**
 * @brief The safety manager's part of the battery undervoltage protection.
 *
 * The stop timeout T counts from the trip, or from the end of the last charge after it, as the
 * battery driver reports it, so a restart of the safety manager neither extends nor shortens it.
 * In STOP mode the drive windows of a trip are counted from the e-stop releases the way the
 * hardware system's guard counts them: a release with no window open opens one. The robot shuts
 * down when the last window ends, or at T, but never inside an open window. A restart loses the
 * count; the guard still holds the e-stop after the last window and T still shuts down.
 * Both modes also count a charger the battery driver has not debounced yet: a robot that a
 * charger powers on, or that reaches one in the last seconds of its last window, would otherwise
 * shut down before the charging counts.
 * Data older than the stale timeout keeps the trip, but no longer counts as charging: a battery
 * driver that stopped publishing cannot hold the shutdown.
 */
class UvpReaction
{
public:
  // Longer than the battery driver needs to learn the charger state after a start.
  static constexpr std::int64_t kDefaultShutdownNoChargeConfirmNs = 10'000'000'000;
  static constexpr double kDefaultStopTimeoutMin = 5.0;
  static constexpr double kMaxStopTimeoutMin = 60.0;
  static constexpr float kDefaultShutdownHostsTimeoutS = 10.0f;
  static constexpr float kMaxShutdownHostsTimeoutS = 30.0f;
  // A charger that reads connected but never charges holds the shutdown for at most
  // this long: well above the battery driver's 5 s charging debounce, so a real charger always gets
  // to charge.
  static constexpr std::int64_t kMaxChargerHoldNs = 60'000'000'000;
  // The battery driver publishes at least once a second.
  static constexpr double kDefaultStaleTimeoutS = 3.0;
  // The battery driver's bounds, the topic not trusted the same way as in the hardware system.
  static constexpr double kDefaultDriveWindowS = 300.0;
  static constexpr double kMaxDriveWindowS = 300.0;
  static constexpr std::uint8_t kDefaultDriveWindows = 1;
  static constexpr std::uint8_t kMaxDriveWindows = 10;

  explicit UvpReaction(
    const std::int64_t shutdown_no_charge_confirm_ns = kDefaultShutdownNoChargeConfirmNs,
    const double stale_timeout_s = kDefaultStaleTimeoutS)
  : shutdown_no_charge_confirm_ns_(shutdown_no_charge_confirm_ns), stale_timeout_s_(stale_timeout_s)
  {
  }

  // The topic is not trusted: a value that is not a finite positive number means the default, a
  // larger one is capped at the battery driver's maximum. Below the driver's minimum is allowed,
  // which the tests use for a T of seconds.
  static double StopTimeoutMin(const float stop_timeout_min);
  static float ShutdownHostsTimeoutS(const float shutdown_hosts_timeout_s);
  static std::int64_t DriveWindowNs(const float drive_window_s);
  static std::uint8_t DriveWindows(const std::uint8_t drive_windows);

  bool Stale(const UvpReactionInput & input) const
  {
    return input.received && input.sample_age_s > stale_timeout_s_;
  }

  UvpReactionActions Update(const UvpReactionInput & input, const std::int64_t now_ns);

  static bool Latches(const UvpReactionInput & input)
  {
    return input.received && input.state == UvpReactionInput::kStateUvp && input.reactions_enabled;
  }

  // True while a trip with reactions holds: every shutdown then takes the UVP sequence.
  bool Latched() const { return latched_; }
  std::optional<double> SecondsToShutdown(const std::int64_t now_ns) const;
  bool ShutdownRequested() const { return shutdown_requested_; }
  std::uint8_t WindowsUsed() const { return windows_used_; }

private:
  bool ChargerHolds(
    const bool charging, const bool charger_connected, const std::int64_t now_ns,
    const std::int64_t sample_age_ns);

  const std::int64_t shutdown_no_charge_confirm_ns_;
  const double stale_timeout_s_;
  std::optional<std::pair<std::uint32_t, std::int64_t>> trip_;
  std::optional<std::int64_t> deadline_ns_;
  std::optional<std::int64_t> no_charge_since_ns_;
  std::optional<std::int64_t> charger_only_since_ns_;
  bool latched_ = false;
  std::optional<std::uint64_t> e_stop_releases_seen_;
  std::uint8_t windows_used_ = 0;
  std::uint8_t windows_allowed_ = kDefaultDriveWindows;
  // Charging once the last window opened hands the shutdown over to T, restarted by the charge.
  bool charged_on_last_window_ = false;
  std::optional<std::int64_t> window_end_ns_;
  bool shutdown_requested_ = false;
};

}  // namespace husarion_ugv_manager

#endif  // HUSARION_UGV_MANAGER_HUSARION_UGV_MANAGER_UVP_REACTION_HPP_
