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

#include "husarion_ugv_manager/lights_manager_node.hpp"

#include <any>
#include <chrono>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "behaviortree_ros2/ros_node_params.hpp"
#include "rclcpp/rclcpp.hpp"

#include "husarion_ugv_utils/moving_average.hpp"

#include "husarion_ugv_manager/behavior_tree_manager.hpp"
#include "husarion_ugv_manager/behavior_tree_utils.hpp"
#include "husarion_ugv_manager/lights_manager_parameters.hpp"

namespace husarion_ugv_manager
{

static_assert(ChargeAsapIndicator::kStateChargeAsap == BatteryProtectionMsg::STATE_CHARGE_ASAP);
static_assert(ChargeAsapIndicator::kStateUvp == BatteryProtectionMsg::STATE_UVP);
static_assert(DriveWindowIndicator::kStateUvp == BatteryProtectionMsg::STATE_UVP);
static_assert(DriveWindowIndicator::kModeStop == BatteryProtectionMsg::MODE_STOP);

namespace
{
// The stale check must not stop when the ROS time does.
std::int64_t SteadyNowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
           std::chrono::steady_clock::now().time_since_epoch())
    .count();
}
}  // namespace

LightsManagerNode::LightsManagerNode(
  const std::string & node_name, const rclcpp::NodeOptions & options)
: Node(node_name, options)
{
  RCLCPP_INFO(this->get_logger(), "Constructing node.");

  this->param_listener_ =
    std::make_shared<lights_manager::ParamListener>(this->get_node_parameters_interface());
  this->params_ = this->param_listener_->get_params();

  const auto battery_percent_window_len = this->params_.battery.percent.window_len;

  battery_percent_ma_ = std::make_unique<husarion_ugv_utils::MovingAverage<double>>(
    battery_percent_window_len, 1.0);

  const auto bt_server_port = this->get_parameter("bt_server_port").as_int();
  const auto initial_blackboard = CreateLightsInitialBlackboard();
  lights_tree_manager_ = std::make_unique<BehaviorTreeManager>(
    "Lights", initial_blackboard, bt_server_port, this->params_.use_groot);

  RCLCPP_INFO(this->get_logger(), "Node constructed successfully.");
}

void LightsManagerNode::Initialize()
{
  RCLCPP_INFO(this->get_logger(), "Initializing.");

  // lights_controller_node, which serves lights/set_animation, starts together with this node.
  const auto startup_timeout = this->params_.ros_communication_timeout.startup;
  if (startup_timeout > 0.0 && !this->params_.startup_services.empty()) {
    behavior_tree_utils::WaitForServices(
      this->shared_from_this(), this->params_.startup_services,
      std::chrono::duration<double>(startup_timeout));
    // A signal during the wait has shut the context down, and nothing more can be created.
    if (!this->get_node_base_interface()->get_context()->is_valid()) {
      return;
    }
  }

  RegisterBehaviorTree();
  lights_tree_manager_->Initialize(factory_);
  tree_reads_charge_asap_ = behavior_tree_utils::TreeReadsEntry(
    lights_tree_manager_->GetTree(), "charge_asap");
  if (this->params_.uvp_enable && !tree_reads_charge_asap_) {
    RCLCPP_WARN(
      this->get_logger(),
      "The lights tree does not read the 'charge_asap' blackboard entry: CRITICAL_BATTERY follows "
      "only the battery percentage, not the battery undervoltage protection. Update the custom "
      "lights tree as described in husarion_ugv_manager/CONFIGURATION.md.");
  }

  using namespace std::placeholders;

  battery_sub_ = this->create_subscription<BatteryStateMsg>(
    "battery/battery_status", 10, std::bind(&LightsManagerNode::BatteryCB, this, _1));
  e_stop_sub_ = this->create_subscription<BoolMsg>(
    "hardware/e_stop", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
    std::bind(&LightsManagerNode::EStopCB, this, _1));

  const double timer_freq = this->params_.timer_frequency;
  const auto timer_period = std::chrono::duration<double>(1.0 / timer_freq);

  lights_tree_timer_ = this->create_wall_timer(
    timer_period, std::bind(&LightsManagerNode::LightsTreeTimerCB, this));

  if (this->params_.uvp_enable) {
    protection_sub_ = this->create_subscription<BatteryProtectionMsg>(
      "battery/protection", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      std::bind(&LightsManagerNode::ProtectionCB, this, _1));
    set_animation_client_ = this->create_client<SetLEDAnimationSrv>("lights/set_animation");
    drive_window_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100), std::bind(&LightsManagerNode::DriveWindowTimerCB, this));
  }

  RCLCPP_INFO(this->get_logger(), "Initialized successfully.");
}

void LightsManagerNode::RegisterBehaviorTree()
{
  const auto bt_project_path = this->params_.bt_project_path;

  const auto plugin_libs = this->params_.plugin_libs;
  const auto ros_plugin_libs = this->params_.ros_plugin_libs;

  const auto service_availability_timeout = this->params_.ros_communication_timeout.availability;
  const auto service_response_timeout = this->params_.ros_communication_timeout.response;

  BT::RosNodeParams params;
  params.nh = this->shared_from_this();
  auto wait_for_server_timeout_s = std::chrono::duration<double>(service_availability_timeout);
  params.wait_for_server_timeout =
    std::chrono::duration_cast<std::chrono::milliseconds>(wait_for_server_timeout_s);
  auto server_timeout_s = std::chrono::duration<double>(service_response_timeout);
  params.server_timeout = std::chrono::duration_cast<std::chrono::milliseconds>(server_timeout_s);

  behavior_tree_utils::RegisterBehaviorTree(
    factory_, bt_project_path, plugin_libs, params, ros_plugin_libs);

  RCLCPP_INFO_STREAM(
    this->get_logger(), "BehaviorTree registered from path '" << bt_project_path << "'");
}

std::map<std::string, std::any> LightsManagerNode::CreateLightsInitialBlackboard()
{
  update_charging_anim_step_ = this->params_.battery.charging_anim_step;
  critical_battery_threshold_percent_ =
    static_cast<float>(this->params_.battery.percent.threshold.critical);
  const float low_battery_anim_period = static_cast<float>(this->params_.battery.anim_period.low);
  const float low_battery_threshold_percent =
    static_cast<float>(this->params_.battery.percent.threshold.low);

  const std::string undefined_charging_anim_percent = "";
  const int undefined_anim_id = -1;

  const std::map<std::string, std::any> lights_initial_bb = {
    {"charging_anim_percent", undefined_charging_anim_percent},
    {"current_anim_id", undefined_anim_id},
    {"current_battery_anim_id", undefined_anim_id},
    {"current_error_anim_id", undefined_anim_id},
    {"charge_asap", false},
    {"uvp_drive_window", false},
    {"CRITICAL_BATTERY_THRESHOLD_PERCENT", critical_battery_threshold_percent_},
    {"LOW_BATTERY_ANIM_PERIOD", low_battery_anim_period},
    {"LOW_BATTERY_THRESHOLD_PERCENT", low_battery_threshold_percent},
    // anim constants
    {"E_STOP_ANIM_ID", unsigned(LEDAnimationMsg::E_STOP)},
    {"READY_ANIM_ID", unsigned(LEDAnimationMsg::READY)},
    {"ERROR_ANIM_ID", unsigned(LEDAnimationMsg::ERROR)},
    {"NO_ERROR_ANIM_ID", unsigned(LEDAnimationMsg::NO_ERROR)},
    {"MANUAL_ACTION_ANIM_ID", unsigned(LEDAnimationMsg::MANUAL_ACTION)},
    {"LOW_BATTERY_ANIM_ID", unsigned(LEDAnimationMsg::LOW_BATTERY)},
    {"CRITICAL_BATTERY_ANIM_ID", unsigned(LEDAnimationMsg::CRITICAL_BATTERY)},
    {"CHARGING_BATTERY_ANIM_ID", unsigned(LEDAnimationMsg::CHARGING_BATTERY)},
    {"BATTERY_CHARGED_ANIM_ID", unsigned(LEDAnimationMsg::BATTERY_CHARGED)},
    {"CHARGER_INSERTED_ANIM_ID", unsigned(LEDAnimationMsg::CHARGER_INSERTED)},
    {"BATTERY_NOMINAL_ANIM_ID", unsigned(LEDAnimationMsg::BATTERY_NOMINAL)},
    {"AUTONOMOUS_READY_ANIM_ID", unsigned(LEDAnimationMsg::AUTONOMOUS_READY)},
    {"AUTONOMOUS_ACTION_ANIM_ID", unsigned(LEDAnimationMsg::AUTONOMOUS_ACTION)},
    {"GOAL_ACHIEVED_ANIM_ID", unsigned(LEDAnimationMsg::GOAL_ACHIEVED)},
    {"BLINKER_LEFT_ANIM_ID", unsigned(LEDAnimationMsg::BLINKER_LEFT)},
    {"BLINKER_RIGHT_ANIM_ID", unsigned(LEDAnimationMsg::BLINKER_RIGHT)},
    {"GOAL_FAILED_ANIM_ID", unsigned(LEDAnimationMsg::GOAL_FAILED)},
    {"FLOOD_LIGHT_ANIM_ID", unsigned(LEDAnimationMsg::FLOOD_LIGHT)},
    // battery status constants
    {"POWER_SUPPLY_STATUS_UNKNOWN", unsigned(BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN)},
    {"POWER_SUPPLY_STATUS_CHARGING", unsigned(BatteryStateMsg::POWER_SUPPLY_STATUS_CHARGING)},
    {"POWER_SUPPLY_STATUS_DISCHARGING", unsigned(BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING)},
    {"POWER_SUPPLY_STATUS_NOT_CHARGING",
     unsigned(BatteryStateMsg::POWER_SUPPLY_STATUS_NOT_CHARGING)},
    {"POWER_SUPPLY_STATUS_FULL", unsigned(BatteryStateMsg::POWER_SUPPLY_STATUS_FULL)},
    // battery health constants
    {"POWER_SUPPLY_HEALTH_OVERHEAT", unsigned(BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERHEAT)},
  };

  RCLCPP_INFO(this->get_logger(), "Blackboard created.");
  return lights_initial_bb;
}

void LightsManagerNode::BatteryCB(const BatteryStateMsg::SharedPtr battery_state)
{
  const auto battery_status = battery_state->power_supply_status;
  const auto battery_health = battery_state->power_supply_health;
  lights_tree_manager_->GetBlackboard()->set<unsigned>("battery_status", battery_status);
  lights_tree_manager_->GetBlackboard()->set<unsigned>("battery_health", battery_health);

  // don't update battery percentage if unknown status or health
  if (
    battery_status != BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN &&
    battery_health != BatteryStateMsg::POWER_SUPPLY_HEALTH_UNKNOWN) {
    battery_percent_ma_->Roll(battery_state->percentage);
  }

  lights_tree_manager_->GetBlackboard()->set<float>(
    "battery_percent", battery_percent_ma_->GetAverage());
  lights_tree_manager_->GetBlackboard()->set<std::string>(
    "battery_percent_round",
    std::to_string(
      round(battery_percent_ma_->GetAverage() / update_charging_anim_step_) *
      update_charging_anim_step_));
}

void LightsManagerNode::EStopCB(const BoolMsg::SharedPtr e_stop)
{
  lights_tree_manager_->GetBlackboard()->set<bool>("e_stop_state", e_stop->data);
  drive_window_indicator_.SetEStop(e_stop->data, SteadyNowNs());
}

void LightsManagerNode::ProtectionCB(const BatteryProtectionMsg::SharedPtr msg)
{
  charge_asap_indicator_.SetProtection(msg->state, msg->reactions_enabled, SteadyNowNs());
  drive_window_indicator_.SetProtection(
    msg->state, msg->mode, msg->reactions_enabled, msg->drive_window_s, msg->trip_id);
}

void LightsManagerNode::DriveWindowTimerCB()
{
  if (!set_animation_client_->service_is_ready()) {
    return;
  }
  const auto command = drive_window_indicator_.Update(SteadyNowNs());
  if (!command.has_value()) {
    return;
  }

  // The countdown shares the battery layer, so the battery animations of the tree hold off until
  // it is cleared.
  if (command->show) {
    lights_tree_manager_->GetBlackboard()->set<bool>("uvp_drive_window", true);
  }

  std::ostringstream param;
  param << std::fixed << std::setprecision(2) << command->remaining_s << " " << command->total_s;
  auto request = std::make_shared<SetLEDAnimationSrv::Request>();
  request->animation.id = LEDAnimationMsg::UVP_DRIVE_WINDOW;
  request->animation.param = param.str();
  request->repeating = true;

  RCLCPP_INFO_STREAM(
    this->get_logger(), (command->show ? "Showing" : "Clearing")
                          << " the UVP drive window countdown (" << param.str() << ").");

  set_animation_client_->async_send_request(
    request,
    [this, command = command.value()](rclcpp::Client<SetLEDAnimationSrv>::SharedFuture future) {
      const auto response = future.get();
      const bool latest = drive_window_indicator_.IsLatest(command);
      if (!response->success) {
        RCLCPP_WARN_STREAM_THROTTLE(
          this->get_logger(), *this->get_clock(), 60000,
          "Failed to set the UVP drive window animation: " << response->message);
        drive_window_indicator_.Resend(command, SteadyNowNs());
        // No countdown on the lights, so nothing to clear: the battery animations resume. The
        // layer still shows the battery animation the tree set, so its id stays valid and it is
        // not sent again on every retry.
        if (latest && !drive_window_indicator_.CountdownAccepted()) {
          lights_tree_manager_->GetBlackboard()->set<bool>("uvp_drive_window", false);
        }
        return;
      }
      drive_window_indicator_.Acknowledge(command);
      // Only now, so a battery animation sent by the tree cannot be overwritten by the clear. A
      // clear answered after a newer show went out leaves the layer to that show.
      if (!command.show && latest) {
        ReleaseBatteryLayer();
      }
    });
}

void LightsManagerNode::ReleaseBatteryLayer()
{
  auto blackboard = lights_tree_manager_->GetBlackboard();
  blackboard->set<bool>("uvp_drive_window", false);
  blackboard->set<int>("current_battery_anim_id", -1);
}

void LightsManagerNode::LightsTreeTimerCB()
{
  if (!SystemReady()) {
    return;
  }

  if (protection_sub_) {
    const auto now_ns = SteadyNowNs();
    auto blackboard = lights_tree_manager_->GetBlackboard();
    blackboard->set<bool>("charge_asap", charge_asap_indicator_.Active(now_ns));
    // No percentage is below 0, so a governing protection is the only source of CRITICAL_BATTERY.
    // A tree that does not read charge_asap keeps the percentage, or it would never show it.
    blackboard->set<float>(
      "CRITICAL_BATTERY_THRESHOLD_PERCENT",
      tree_reads_charge_asap_ && charge_asap_indicator_.Governs(now_ns)
        ? 0.0f
        : critical_battery_threshold_percent_);
  }

  lights_tree_manager_->TickOnce();

  if (lights_tree_manager_->GetTreeStatus() == BT::NodeStatus::FAILURE) {
    RCLCPP_WARN(this->get_logger(), "Lights behavior tree returned FAILURE status");
  }
}

bool LightsManagerNode::SystemReady()
{
  if (
    !lights_tree_manager_->GetBlackboard()->getEntry("e_stop_state") ||
    !lights_tree_manager_->GetBlackboard()->getEntry("battery_status")) {
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Waiting for required system messages to arrive.");
    return false;
  }

  return true;
}

}  // namespace husarion_ugv_manager
