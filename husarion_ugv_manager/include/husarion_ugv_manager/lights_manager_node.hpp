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

#ifndef HUSARION_UGV_MANAGER_HUSARION_UGV_MANAGER_LIGHTS_MANAGER_NODE_HPP_
#define HUSARION_UGV_MANAGER_HUSARION_UGV_MANAGER_LIGHTS_MANAGER_NODE_HPP_

#include <cstddef>
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/bool.hpp"

#include "husarion_ugv_msgs/msg/battery_protection.hpp"
#include "husarion_ugv_msgs/msg/led_animation.hpp"
#include "husarion_ugv_msgs/srv/set_led_animation.hpp"

#include "husarion_ugv_utils/moving_average.hpp"

#include "husarion_ugv_manager/behavior_tree_manager.hpp"
#include "husarion_ugv_manager/charge_asap_indicator.hpp"
#include "husarion_ugv_manager/drive_window_indicator.hpp"
#include "husarion_ugv_manager/lights_manager_parameters.hpp"

namespace husarion_ugv_manager
{

using BatteryProtectionMsg = husarion_ugv_msgs::msg::BatteryProtection;
using BatteryStateMsg = sensor_msgs::msg::BatteryState;
using BoolMsg = std_msgs::msg::Bool;
using LEDAnimationMsg = husarion_ugv_msgs::msg::LEDAnimation;
using SetLEDAnimationSrv = husarion_ugv_msgs::srv::SetLEDAnimation;

/**
 * @brief This class is responsible for creating a BehaviorTree responsible for lights management,
 * spinning it, and updating blackboard entries based on subscribed topics.
 */
class LightsManagerNode : public rclcpp::Node
{
public:
  LightsManagerNode(
    const std::string & node_name, const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~LightsManagerNode() {}

  void Initialize();

protected:
  void DeclareParameters();
  void RegisterBehaviorTree();
  std::map<std::string, std::any> CreateLightsInitialBlackboard();

  /**
   * @brief Checks whether the required blackboard entries for the lights tree are present. These
   * entries are usually updated when the first ROS message containing required information is
   * received.
   *
   * @return True if all required blackboard entries are present.
   */
  bool SystemReady();

  std::unique_ptr<BehaviorTreeManager> lights_tree_manager_;
  // BatteryProtection DRIVE_WINDOW_S, fixed; a test may shorten it.
  float uvp_drive_window_s_ = BatteryProtectionMsg::DRIVE_WINDOW_S;

private:
  void BatteryCB(const BatteryStateMsg::SharedPtr battery);
  void EStopCB(const BoolMsg::SharedPtr e_stop);
  void LightsTreeTimerCB();
  void ProtectionCB(const BatteryProtectionMsg::SharedPtr msg);
  void DriveWindowTimerCB();
  void ReleaseBatteryLayer();

  float update_charging_anim_step_;

  std::shared_ptr<lights_manager::ParamListener> param_listener_;
  lights_manager::Params params_;

  rclcpp::Subscription<BatteryStateMsg>::SharedPtr battery_sub_;
  rclcpp::Subscription<BoolMsg>::SharedPtr e_stop_sub_;
  rclcpp::TimerBase::SharedPtr lights_tree_timer_;

  // Only when the battery undervoltage protection is enabled.
  rclcpp::Subscription<BatteryProtectionMsg>::SharedPtr protection_sub_;
  ChargeAsapIndicator charge_asap_indicator_;
  float critical_battery_threshold_percent_ = 0.1f;
  bool tree_reads_charge_asap_ = false;
  rclcpp::Client<SetLEDAnimationSrv>::SharedPtr set_animation_client_;
  rclcpp::TimerBase::SharedPtr drive_window_timer_;
  DriveWindowIndicator drive_window_indicator_;

  std::unique_ptr<husarion_ugv_utils::MovingAverage<double>> battery_percent_ma_;
  BT::BehaviorTreeFactory factory_;
};

}  // namespace husarion_ugv_manager

#endif  // HUSARION_UGV_MANAGER_HUSARION_UGV_MANAGER_LIGHTS_MANAGER_NODE_HPP_
