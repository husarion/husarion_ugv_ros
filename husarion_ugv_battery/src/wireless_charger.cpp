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

#include "husarion_ugv_battery/wireless_charger.hpp"

#include <cstdint>
#include <limits>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace husarion_ugv_battery
{

WirelessCharger::WirelessCharger(const rclcpp::Node::SharedPtr & node, const Params & params)
: params_(params), last_receipt_time_(std::int64_t(0), RCL_ROS_TIME)
{
  auto clock = node->get_clock();
  wibotic_info_sub_ = node->create_subscription<WiboticInfoMsg>(
    "wibotic_info", rclcpp::SensorDataQoS(),
    [this, clock](const WiboticInfoMsg::SharedPtr msg) { HandleMessage(*msg, clock->now()); });
}

void WirelessCharger::HandleMessage(const WiboticInfoMsg & msg, const rclcpp::Time & receipt_time)
{
  last_msg_ = msg;
  last_receipt_time_ = receipt_time;
}

void WirelessCharger::Update(const rclcpp::Time & now)
{
  // A negative age (the clock stepped back) is not fresh either.
  const auto age = now - last_receipt_time_;
  has_data_ = last_msg_.has_value() && age >= rclcpp::Duration(0, 0) &&
              age <= rclcpp::Duration::from_seconds(params_.timeout);
  if (!has_data_) {
    charging_ = false;
    return;
  }

  // Hysteresis, so the current tapering at the end of a charge does not flicker the status.
  const float threshold = charging_ ? params_.charging_current_threshold / 2.0f
                                    : params_.charging_current_threshold;
  charging_ = last_msg_->i_charger >= threshold;
}

float WirelessCharger::GetCurrent() const
{
  return has_data_ ? last_msg_->i_charger : std::numeric_limits<float>::quiet_NaN();
}

std::string WirelessCharger::GetStateName() const
{
  if (!has_data_) {
    return "No data";
  }
  return charging_ ? "Charging" : "Idle";
}

}  // namespace husarion_ugv_battery
