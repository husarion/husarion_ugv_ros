// Copyright 2024 Husarion S.A.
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

#include "husarion_ugv_battery/battery_publisher/battery_publisher.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include "diagnostic_updater/diagnostic_updater.hpp"
#include "rclcpp/rclcpp.hpp"

namespace husarion_ugv_battery
{

BatteryPublisher::BatteryPublisher(
  const rclcpp::Node::SharedPtr & node,
  const std::shared_ptr<diagnostic_updater::Updater> & diagnostic_updater,
  const double battery_timeout, const float low_battery_percentage)
: node_(std::move(node)),
  diagnostic_updater_(std::move(diagnostic_updater)),
  low_battery_percentage_(low_battery_percentage),
  battery_timeout_(battery_timeout)
{
  charger_connected_ = false;
  last_battery_info_time_ = rclcpp::Time(std::int64_t(0), RCL_ROS_TIME);

  io_state_sub_ = node->create_subscription<IOStateMsg>(
    "hardware/io_state", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
    [&](const IOStateMsg::SharedPtr msg) {
      charger_connected_ = msg->charger_connected;
      charger_enabled_ = msg->charger_enabled;
    });

  diagnostic_updater_->add("Battery errors", this, &BatteryPublisher::DiagnoseErrors);
  diagnostic_updater_->add("Battery status", this, &BatteryPublisher::DiagnoseStatus);
}

void BatteryPublisher::EnableWirelessCharger(const WirelessCharger::Params & params)
{
  if (auto node = node_.lock()) {
    wireless_charger_ = std::make_unique<WirelessCharger>(node, params);
  }
}

void BatteryPublisher::Publish()
{
  try {
    this->Update();
    last_battery_info_time_ = GetClock()->now();
  } catch (const std::runtime_error & e) {
    RCLCPP_WARN_STREAM_THROTTLE(
      GetLogger(), *GetClock(), 1000,
      "An exception occurred while reading battery data: " << e.what());

    // Kept for the diagnostic tasks rather than broadcast: this runs at 10 Hz, and a broadcast
    // per failed read flooded /diagnostics exactly when the robot was already in trouble.
    last_read_error_ = e.what();
    ++read_failures_since_report_;
  }

  if (TimeoutReached()) {
    this->Reset();
  }

  this->PublishBatteryState();
  this->PublishChargingStatus();
  this->LogErrors();
}

bool BatteryPublisher::TimeoutReached()
{
  return (GetClock()->now() - last_battery_info_time_) >
         rclcpp::Duration::from_seconds(battery_timeout_);
}

bool BatteryPublisher::DiagnoseMissingData(diagnostic_updater::DiagnosticStatusWrapper & status)
{
  const auto read_failures = read_failures_since_report_;
  read_failures_since_report_ = 0;
  reads_failed_in_report_ = read_failures > 0;

  if (TimeoutReached()) {
    std::string message = "No battery data";
    if (last_battery_info_time_.nanoseconds() != 0) {
      const auto seconds = (GetClock()->now() - last_battery_info_time_).seconds();
      message += " for " + std::to_string(static_cast<int>(seconds)) + " s";
    }
    if (read_failures > 0) {
      message += ": " + last_read_error_;
    }
    status.summary(diagnostic_updater::DiagnosticStatusWrapper::STALE, message);
    return true;
  }

  if (read_failures > 0) {
    status.add("Failed reads since the last report", read_failures);
    status.add("Last read error", last_read_error_);
  } else {
    last_read_error_.clear();
  }
  return false;
}

void BatteryPublisher::WarnOnReadFailures(
  diagnostic_updater::DiagnosticStatusWrapper & status) const
{
  if (reads_failed_in_report_) {
    status.mergeSummary(
      diagnostic_updater::DiagnosticStatusWrapper::WARN,
      "Error reading battery data: " + last_read_error_);
  }
}

void BatteryPublisher::AddMeasurement(
  diagnostic_updater::DiagnosticStatusWrapper & status, const std::string & key, const float value)
{
  if (std::isnan(value)) {
    status.add(key, "n/a");
  } else {
    status.add(key, value);
  }
}

void BatteryPublisher::AddBatteryState(
  diagnostic_updater::DiagnosticStatusWrapper & status, const BatteryStateMsg & battery_state,
  const std::string & key_prefix)
{
  const auto key = [&key_prefix](const std::string & name) {
    if (key_prefix.empty()) {
      return name;
    }
    auto lower_name = name;
    lower_name[0] = static_cast<char>(std::tolower(lower_name[0]));
    return key_prefix + " " + lower_name;
  };

  AddMeasurement(status, key("Voltage (V)"), battery_state.voltage);
  AddMeasurement(status, key("Percentage (%)"), battery_state.percentage * 100.0f);
  AddMeasurement(status, key("Temperature (\u00B0C)"), battery_state.temperature);
  status.add(key("Health"), MapPowerSupplyHealthToString(battery_state.power_supply_health));
}

void BatteryPublisher::WarnOnBatteryState(
  const BatteryStateMsg & battery_state, unsigned char & level, std::string & message) const
{
  if (battery_state.percentage < low_battery_percentage_) {
    AddWarning(level, message, "Battery low.");
  }

  // A charger disabled on request does not charge on purpose, and a nearly full battery takes only
  // a trickle.
  if (
    charger_enabled_ &&
    battery_state.power_supply_status == BatteryStateMsg::POWER_SUPPLY_STATUS_NOT_CHARGING &&
    !(battery_state.percentage >= kNearFullPercentage)) {
    AddWarning(level, message, "Charger plugged in, but the battery is not charging.");
  }
}

void BatteryPublisher::AddWarning(
  unsigned char & level, std::string & message, const std::string & reason)
{
  if (level == diagnostic_updater::DiagnosticStatusWrapper::OK) {
    message = reason;
  } else if (message.find(reason) == std::string::npos) {
    message += " " + reason;
  }
  level = std::max(
    level, static_cast<unsigned char>(diagnostic_updater::DiagnosticStatusWrapper::WARN));
}

std::string BatteryPublisher::MapPowerSupplyHealthToString(const std::uint8_t power_supply_health)
{
  switch (power_supply_health) {
    case BatteryStateMsg::POWER_SUPPLY_HEALTH_GOOD:
      return "Good";
    case BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERHEAT:
      return "Overheat";
    case BatteryStateMsg::POWER_SUPPLY_HEALTH_DEAD:
      return "Dead";
    case BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERVOLTAGE:
      return "Overvoltage";
    case BatteryStateMsg::POWER_SUPPLY_HEALTH_COLD:
      return "Cold";
    default:
      return "Unknown";
  }
}

void BatteryPublisher::BatteryStatusLogger(const BatteryStateMsg & battery_state)
{
  std::string msg{};

  switch (battery_state.power_supply_status) {
    case BatteryStateMsg::POWER_SUPPLY_STATUS_NOT_CHARGING:
      msg =
        "The charger has been plugged in, but the charging process has not started. Check if the "
        "charger is connected to a power source.";

      RCLCPP_WARN_STREAM_THROTTLE(GetLogger(), *GetClock(), 10000, msg);
      break;

    case BatteryStateMsg::POWER_SUPPLY_STATUS_CHARGING:
      msg = "The robot is charging. Current battery percentage: " +
            std::to_string(static_cast<int>(round(battery_state.percentage * 100.0))) + "%.";

      RCLCPP_INFO_STREAM_THROTTLE(GetLogger(), *GetClock(), 600000, msg);
      break;

    case BatteryStateMsg::POWER_SUPPLY_STATUS_FULL:
      msg = "The battery is fully charged. Robot can be disconnected from the charger.";

      RCLCPP_INFO_STREAM_THROTTLE(GetLogger(), *GetClock(), 600000, msg);
      break;

    default:
      break;
  }
}

ChargerState BatteryPublisher::UpdateChargerState()
{
  charger_state_ = ChargerState{};
  charger_state_.wired_connected = charger_connected_;
  if (wireless_charger_) {
    wireless_charger_->Update(GetClock()->now());
    charger_state_.wireless_charging = wireless_charger_->IsCharging();
    charger_state_.wireless_current = wireless_charger_->GetCurrent();
  }
  return charger_state_;
}

void BatteryPublisher::ApplyWirelessChargeCurrent(ChargingStatusMsg & charging_status) const
{
  if (
    charging_status.charging && charger_state_.wireless_charging &&
    !(charging_status.current >= Battery::kChargingCurrentTresh)) {
    charging_status.current = charger_state_.wireless_current;
  }
}

void BatteryPublisher::DiagnoseCharger(
  diagnostic_updater::DiagnosticStatusWrapper & status, const std::uint8_t charger_type,
  unsigned char & level, std::string & message) const
{
  status.add("Charger type", MapChargerTypeToString(charger_type));
  if (!wireless_charger_) {
    return;
  }

  status.add("Wireless charger", wireless_charger_->GetStateName());
  AddMeasurement(status, "Wireless charge current (A)", wireless_charger_->GetCurrent());

  // The wired and the wireless charger feed the same charging input, which can blow the battery
  // fuse (WCH01 manual).
  if (charger_state_.wired_connected && charger_state_.wireless_charging) {
    const std::string reason =
      "Wired charger plugged in while charging wirelessly, disconnect the wired charger.";
    message = level == diagnostic_updater::DiagnosticStatusWrapper::OK ? reason
                                                                       : message + " " + reason;
    level = diagnostic_updater::DiagnosticStatusWrapper::ERROR;
  }
}

std::string BatteryPublisher::MapChargerTypeToString(const std::uint8_t charger_type)
{
  switch (charger_type) {
    case ChargingStatusMsg::WIRED:
      return "Wired";
    case ChargingStatusMsg::WIRELESS:
      return "Wireless";
    default:
      return "None";
  }
}

std::string BatteryPublisher::MapPowerSupplyStatusToString(uint8_t power_supply_status) const
{
  switch (power_supply_status) {
    case BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN:
      return "Unknown";
    case BatteryStateMsg::POWER_SUPPLY_STATUS_CHARGING:
      return "Charging";
    case BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING:
      return "Discharging";
    case BatteryStateMsg::POWER_SUPPLY_STATUS_NOT_CHARGING:
      return "Plugged and not charging";
    case BatteryStateMsg::POWER_SUPPLY_STATUS_FULL:
      return "Battery full";
    default:
      return "Invalid status";
  }
}

rclcpp::Logger BatteryPublisher::GetLogger()
{
  if (auto node = node_.lock()) {
    return node->get_logger();
  }
  return rclcpp::get_logger("battery_publisher");
}

rclcpp::Clock::SharedPtr BatteryPublisher::GetClock()
{
  if (auto node = node_.lock()) {
    return node->get_clock();
  }
  return std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
}

}  // namespace husarion_ugv_battery
