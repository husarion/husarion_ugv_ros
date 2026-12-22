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

#ifndef HUSARION_UGV_BATTERY_HUSARION_UGV_BATTERY_BATTERY_BATTERY_HPP_
#define HUSARION_UGV_BATTERY_HUSARION_UGV_BATTERY_BATTERY_BATTERY_HPP_

#include <algorithm>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/battery_state.hpp"

#include "husarion_ugv_msgs/msg/charging_status.hpp"

namespace husarion_ugv_battery
{

using BatteryStateMsg = sensor_msgs::msg::BatteryState;
using ChargingStatusMsg = husarion_ugv_msgs::msg::ChargingStatus;

struct ChargerState
{
  // CHRG_SENSE, the wired charger input.
  bool wired_connected = false;
  bool wireless_charging = false;
  // Measured by the wireless charger, NaN without data.
  float wireless_current = std::numeric_limits<float>::quiet_NaN();
};

class Battery
{
public:
  Battery() {}
  virtual ~Battery() {}

  virtual bool Present() = 0;
  virtual void Update(const rclcpp::Time & header_stamp, const ChargerState & charger) = 0;
  virtual void Reset(const rclcpp::Time & header_stamp) = 0;

  virtual float GetLoadCurrent() = 0;
  virtual std::string GetSourceName() const { return "unknown"; }

  bool HasErrorMsg() const { return !error_msg_.empty(); }
  bool HasWarningMsg() const { return !warning_msg_.empty(); }

  std::string GetErrorMsg() const { return error_msg_; }
  std::string GetWarningMsg() const { return warning_msg_; }
  BatteryStateMsg GetBatteryMsg() const { return battery_state_; }

  static constexpr float kChargingCurrentTresh = 0.1;
  static constexpr float kDefaultDeadBatteryVoltage = 30.0;
  // Below this averaged voltage for kBatteryDeadDetectionTimeout the health reads DEAD and the
  // safety manager shuts the robot down.
  void SetDeadBatteryVoltage(const float voltage) { dead_battery_voltage_ = voltage; }
  float GetDeadBatteryVoltage() const { return dead_battery_voltage_; }
  BatteryStateMsg GetBatteryMsgRaw() const { return battery_state_raw_; }
  ChargingStatusMsg GetChargingStatus() const { return charging_status_; }
  // Wireless charging seen by this battery's own charge current, without the shared charger state.
  virtual bool DetectsWirelessCharging() const { return false; }

  // Called by Update() with each raw voltage read and whether the read is plausible as far as the
  // battery can tell (a thermistor reading), then with the raw discharge current. Used by the
  // undervoltage protection, unset by default.
  using VoltageObserver = std::function<void(float voltage, bool temperature_valid)>;
  using CurrentObserver = std::function<void(float current)>;
  void SetProtectionObservers(
    const VoltageObserver & voltage_observer, const CurrentObserver & current_observer)
  {
    voltage_observer_ = voltage_observer;
    current_observer_ = current_observer;
  }

protected:
  void SetErrorMsg(const std::string & error_msg) { error_msg_ = error_msg; }
  void SetWarningMsg(const std::string & warning_msg) { warning_msg_ = warning_msg; }

  float GetBatteryPercent(const float voltage) const
  {
    for (int i = 0; i < 5; i++) {
      if (voltage > battery_approx_ranges[i]) {
        return std::clamp(
          (battery_approx_a_values[i] * voltage + battery_approx_b_values[i]) / 100, 0.0f, 1.0f);
      }
    }
    return std::clamp(
      (battery_approx_a_values[5] * voltage + battery_approx_b_values[5]) / 100, 0.0f, 1.0f);
  }

  void ResetBatteryMsgs(const rclcpp::Time & header_stamp)
  {
    ResetBatteryState(header_stamp);
    ResetChargingStatus(header_stamp);
  }

  void ResetBatteryState(const rclcpp::Time & header_stamp)
  {
    battery_state_.header.stamp = header_stamp;
    battery_state_.voltage = std::numeric_limits<float>::quiet_NaN();
    battery_state_.temperature = std::numeric_limits<float>::quiet_NaN();
    battery_state_.current = std::numeric_limits<float>::quiet_NaN();
    battery_state_.percentage = std::numeric_limits<float>::quiet_NaN();
    battery_state_.capacity = std::numeric_limits<float>::quiet_NaN();
    battery_state_.design_capacity = kDesignedCapacity;
    battery_state_.charge = std::numeric_limits<float>::quiet_NaN();
    battery_state_.cell_voltage = std::vector<float>(
      kNumberOfCells, std::numeric_limits<float>::quiet_NaN());
    battery_state_.cell_temperature = std::vector<float>(
      kNumberOfCells, std::numeric_limits<float>::quiet_NaN());
    battery_state_.power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN;
    battery_state_.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_UNKNOWN;
    battery_state_.power_supply_technology = BatteryStateMsg::POWER_SUPPLY_TECHNOLOGY_LION;
    battery_state_.present = true;
    battery_state_.location = kLocation;

    battery_state_raw_ = battery_state_;
  }

  void ResetChargingStatus(const rclcpp::Time & header_stamp)
  {
    charging_status_.header.stamp = header_stamp;
    charging_status_.charging = false;
    charging_status_.current = std::numeric_limits<float>::quiet_NaN();
    charging_status_.current_battery_1 = std::numeric_limits<float>::quiet_NaN();
    charging_status_.current_battery_2 = std::numeric_limits<float>::quiet_NaN();
    charging_status_.charger_type = ChargingStatusMsg::UNKNOWN;
  }

  static std::uint8_t GetChargerType(const ChargerState & charger)
  {
    if (charger.wired_connected) {
      return ChargingStatusMsg::WIRED;
    }
    if (charger.wireless_charging) {
      return ChargingStatusMsg::WIRELESS;
    }
    return ChargingStatusMsg::UNKNOWN;
  }

  bool IsBatteryDead(const rclcpp::Time & header_stamp, const float voltage)
  {
    if (voltage > kVBatFatalMinRangeMin && voltage < dead_battery_voltage_) {
      if (!battery_dead_detection_time_.has_value()) {
        battery_dead_detection_time_ = header_stamp;
      } else if (
        (header_stamp - battery_dead_detection_time_.value()) >
        std::chrono::duration<float>(kBatteryDeadDetectionTimeout)) {
        return true;
      }
    } else {
      battery_dead_detection_time_.reset();
    }

    return false;
  }

  static constexpr int kNumberOfCells = 10;
  static constexpr int kBatPresentMeanLen = 10;
  static constexpr float kBatDetectTresh = 3.03;
  static constexpr float kVBatFatalMinRangeMin = 20.0;
  static constexpr float kVBatFatalMax = 43.0;
  static constexpr float kLowBatTemp = -10.0;
  static constexpr float kOverheatBatTemp = 45.0;
  static constexpr float kDesignedCapacity = 20.0;
  static constexpr float kBatteryDeadDetectionTimeout = 2.0;
  static constexpr std::string_view kLocation = "user_compartment";

  static constexpr float battery_approx_ranges[5] = {41.25, 37.0, 36.0, 35.0, 33.7};
  static constexpr float battery_approx_a_values[6] = {8.665, 9.153, 19.8, 22.84, 10.538, 0.989};
  static constexpr float battery_approx_b_values[6] = {-258.73, -278.861, -672.6,
                                                       -782.04, -351.47,  -29.669};

  VoltageObserver voltage_observer_;
  CurrentObserver current_observer_;

  std::string error_msg_;
  std::string warning_msg_;
  BatteryStateMsg battery_state_;
  BatteryStateMsg battery_state_raw_;
  ChargingStatusMsg charging_status_;
  std::optional<rclcpp::Time> battery_dead_detection_time_;
  float dead_battery_voltage_ = kDefaultDeadBatteryVoltage;
};

}  // namespace husarion_ugv_battery

#endif  // HUSARION_UGV_BATTERY_HUSARION_UGV_BATTERY_BATTERY_BATTERY_HPP_
