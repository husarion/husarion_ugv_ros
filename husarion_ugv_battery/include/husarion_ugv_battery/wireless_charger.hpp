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

#ifndef HUSARION_UGV_BATTERY_HUSARION_UGV_BATTERY_WIRELESS_CHARGER_HPP_
#define HUSARION_UGV_BATTERY_HUSARION_UGV_BATTERY_WIRELESS_CHARGER_HPP_

#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "wibotic_msgs/msg/wibotic_info.hpp"

namespace husarion_ugv_battery
{

using WiboticInfoMsg = wibotic_msgs::msg::WiboticInfo;

/**
 * @brief Tells from the WiBotic on-board charger data whether the robot charges wirelessly.
 */
class WirelessCharger
{
public:
  struct Params
  {
    double timeout;
    float charging_current_threshold;
  };

  WirelessCharger(const rclcpp::Node::SharedPtr & node, const Params & params);

  // The subscription callback, public for tests.
  void HandleMessage(const WiboticInfoMsg & msg, const rclcpp::Time & receipt_time);

  // Call once per battery update, before reading the state.
  void Update(const rclcpp::Time & now);

  bool HasData() const { return has_data_; }
  bool IsCharging() const { return charging_; }
  // NaN without fresh data.
  float GetCurrent() const;
  std::string GetStateName() const;

private:
  const Params params_;
  std::optional<WiboticInfoMsg> last_msg_;
  // Receipt time on this node's clock: the publisher may run on another host with a skewed clock.
  rclcpp::Time last_receipt_time_;
  bool has_data_ = false;
  bool charging_ = false;
  rclcpp::Subscription<WiboticInfoMsg>::SharedPtr wibotic_info_sub_;
};

}  // namespace husarion_ugv_battery

#endif  // HUSARION_UGV_BATTERY_HUSARION_UGV_BATTERY_WIRELESS_CHARGER_HPP_
