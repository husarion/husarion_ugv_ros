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

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "ament_index_cpp/get_package_share_path.hpp"
#include "behaviortree_cpp/basic_types.h"
#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "husarion_ugv_msgs/msg/io_state.hpp"
#include "husarion_ugv_msgs/msg/system_status.hpp"

#include <husarion_ugv_manager/safety_manager_node.hpp>
#include <utils/behavior_tree_test_utils.hpp>

using BoolMsg = std_msgs::msg::Bool;
using BatteryStateMsg = sensor_msgs::msg::BatteryState;
using IOStateMsg = husarion_ugv_msgs::msg::IOState;
using SystemStatusMsg = husarion_ugv_msgs::msg::SystemStatus;
using SetBoolSrv = std_srvs::srv::SetBool;
using TriggerSrv = std_srvs::srv::Trigger;

class SafetyManagerNodeWrapper : public husarion_ugv_manager::SafetyManagerNode
{
public:
  SafetyManagerNodeWrapper(
    const std::string & node_name, const rclcpp::NodeOptions options = rclcpp::NodeOptions())
  : SafetyManagerNode(node_name, options)
  {
  }

  ~SafetyManagerNodeWrapper() {}

  BT::BehaviorTreeFactory & GetFactory() { return this->factory_; }
  BT::NodeStatus GetSafetyTreeStatus() { return this->safety_tree_manager_->GetTreeStatus(); }
  BT::NodeStatus GetShutdownTreeStatus() { return this->shutdown_tree_manager_->GetTreeStatus(); }

  template <typename T>
  void SetSafetyTreeBlackboard(const std::string name, const T value)
  {
    this->safety_tree_manager_->GetBlackboard()->set<T>(name, value);
  }
};

class TestSafetyBehaviorTree : public testing::Test
{
public:
  TestSafetyBehaviorTree();
  ~TestSafetyBehaviorTree();

protected:
  std::vector<rclcpp::Parameter> CreateTestParameters() const;
  bool SpinWhileRunning();
  void SpinFor(const std::chrono::milliseconds & duration);
  bool SpinUntil(std::function<bool()> condition, const std::chrono::milliseconds & timeout);
  void WaitForStartupFanOff();
  void SetCriticalBatTemp();
  void SetSafetyBlackboardDefaultStates();
  void RemoveEStopTriggerServer();

  static constexpr float kFanTurnOffTimeout = 0.01;
  static constexpr float kCriticalBatTemp = 55.1;
  // ros_communication_timeout.response default of the safety manager.
  static constexpr float kResponseTimeout = 1.0;
  // A service call takes two ticks at 10 Hz, so a few calls in a row fit with a wide margin.
  static constexpr std::chrono::milliseconds kStepTimeout{3000};
  static constexpr float kBatteryOptimalTemp = 22.0;

  bool fan_state_ = false;
  bool aux_power_state_ = true;
  bool e_stop_triggered_ = false;
  bool fan_success_ = true;
  int fan_rejected_requests_ = 0;
  bool aux_power_success_ = true;
  bool e_stop_trigger_success_ = true;
  std::shared_ptr<SafetyManagerNodeWrapper> safety_manager_node_;

private:
  void FanServerCB(
    const SetBoolSrv::Request::SharedPtr & request, SetBoolSrv::Response::SharedPtr response);
  void AUXPowerServerCB(
    const SetBoolSrv::Request::SharedPtr & request, SetBoolSrv::Response::SharedPtr response);
  void EStopTriggerSrvCB(
    const TriggerSrv::Request::SharedPtr & /*request*/, TriggerSrv::Response::SharedPtr response);

  rclcpp::Service<SetBoolSrv>::SharedPtr fan_server_;
  rclcpp::Service<SetBoolSrv>::SharedPtr aux_power_server_;
  rclcpp::Service<TriggerSrv>::SharedPtr e_stop_trigger_server_;
};

TestSafetyBehaviorTree::TestSafetyBehaviorTree()
{
  using namespace std::placeholders;

  rclcpp::init(0, nullptr);

  rclcpp::NodeOptions options;
  options.parameter_overrides(CreateTestParameters());

  safety_manager_node_ = std::make_shared<SafetyManagerNodeWrapper>("test_safety_manager", options);

  fan_server_ = safety_manager_node_->create_service<SetBoolSrv>(
    "hardware/fan_enable", std::bind(&TestSafetyBehaviorTree::FanServerCB, this, _1, _2));
  aux_power_server_ = safety_manager_node_->create_service<SetBoolSrv>(
    "hardware/aux_power_enable",
    std::bind(&TestSafetyBehaviorTree::AUXPowerServerCB, this, _1, _2));
  e_stop_trigger_server_ = safety_manager_node_->create_service<TriggerSrv>(
    "hardware/e_stop_trigger", std::bind(&TestSafetyBehaviorTree::EStopTriggerSrvCB, this, _1, _2));

  // Replace shutdown bt nodes to avoid turning off the test devices
  safety_manager_node_->GetFactory().addSubstitutionRule("ExecuteCommand", "AlwaysSuccess");
  safety_manager_node_->GetFactory().addSubstitutionRule("ShutdownHostsFromFile", "AlwaysSuccess");
  safety_manager_node_->Initialize();
}

TestSafetyBehaviorTree::~TestSafetyBehaviorTree() { rclcpp::shutdown(); }

std::vector<rclcpp::Parameter> TestSafetyBehaviorTree::CreateTestParameters() const
{
  const auto panther_manager_pkg_path =
    ament_index_cpp::get_package_share_path("husarion_ugv_manager").string();
  const std::string bt_project_path = panther_manager_pkg_path + "/behavior_trees/SafetyBT.btproj";

  std::vector<std::string> plugin_libs;
  plugin_libs.push_back("tick_after_timeout_bt_node");
  plugin_libs.push_back("execute_command_bt_node");
  plugin_libs.push_back("shutdown_hosts_from_file_bt_node");
  plugin_libs.push_back("signal_shutdown_bt_node");

  std::vector<std::string> ros_plugin_libs;
  ros_plugin_libs.push_back("call_set_bool_service_bt_node");
  ros_plugin_libs.push_back("call_trigger_service_bt_node");

  std::vector<rclcpp::Parameter> params;
  params.push_back(rclcpp::Parameter("bt_project_path", bt_project_path));
  params.push_back(rclcpp::Parameter("plugin_libs", plugin_libs));
  params.push_back(rclcpp::Parameter("ros_plugin_libs", ros_plugin_libs));
  params.push_back(rclcpp::Parameter("fan_turn_off_timeout", kFanTurnOffTimeout));

  return params;
}

bool TestSafetyBehaviorTree::SpinWhileRunning()
{
  return behavior_tree::test_utils::SpinWhileRunning(
    safety_manager_node_, [&]() { return safety_manager_node_->GetSafetyTreeStatus(); },
    std::chrono::milliseconds(1000));
}

void TestSafetyBehaviorTree::SpinFor(const std::chrono::milliseconds & duration)
{
  const auto end = std::chrono::steady_clock::now() + duration;
  while (std::chrono::steady_clock::now() < end) {
    husarion_ugv_utils::test_utils::SpinSome(safety_manager_node_);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

bool TestSafetyBehaviorTree::SpinUntil(
  std::function<bool()> condition, const std::chrono::milliseconds & timeout)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (!condition()) {
    if (std::chrono::steady_clock::now() >= end) {
      return false;
    }
    husarion_ugv_utils::test_utils::SpinSome(safety_manager_node_);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return true;
}

void TestSafetyBehaviorTree::WaitForStartupFanOff()
{
  // The startup fan goes on first and off after kFanTurnOffTimeout, so only the branch under test
  // can turn it on afterwards.
  ASSERT_TRUE(SpinUntil([&]() { return fan_state_ || !fan_success_; }, kStepTimeout));
  ASSERT_TRUE(SpinUntil([&]() { return !fan_state_; }, kStepTimeout));
}

void TestSafetyBehaviorTree::SetCriticalBatTemp()
{
  safety_manager_node_->SetSafetyTreeBlackboard(
    "battery_health", BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERHEAT);
  safety_manager_node_->SetSafetyTreeBlackboard("bat_temp", kCriticalBatTemp);
}

void TestSafetyBehaviorTree::RemoveEStopTriggerServer()
{
  e_stop_trigger_server_.reset();
  const auto service_name =
    safety_manager_node_->get_node_base_interface()->resolve_topic_or_service_name(
      "hardware/e_stop_trigger", true);
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (safety_manager_node_->count_services(service_name) > 0 &&
         std::chrono::steady_clock::now() < end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(safety_manager_node_->count_services(service_name), 0u);
}

void TestSafetyBehaviorTree::SetSafetyBlackboardDefaultStates()
{
  safety_manager_node_->SetSafetyTreeBlackboard("e_stop_state", false);
  safety_manager_node_->SetSafetyTreeBlackboard(
    "battery_status", BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING);
  safety_manager_node_->SetSafetyTreeBlackboard(
    "battery_health", BatteryStateMsg::POWER_SUPPLY_HEALTH_GOOD);
  safety_manager_node_->SetSafetyTreeBlackboard("bat_temp", kBatteryOptimalTemp);
  safety_manager_node_->SetSafetyTreeBlackboard("aux_state", true);
  safety_manager_node_->SetSafetyTreeBlackboard("fan_state", false);
  safety_manager_node_->SetSafetyTreeBlackboard("cpu_temp", 0.0f);
  safety_manager_node_->SetSafetyTreeBlackboard("driver_temp", 0.0f);
}

void TestSafetyBehaviorTree::FanServerCB(
  const SetBoolSrv::Request::SharedPtr & request, SetBoolSrv::Response::SharedPtr response)
{
  response->success = fan_success_;
  if (!fan_success_) {
    fan_rejected_requests_++;
    return;
  }
  fan_state_ = request->data;
  safety_manager_node_->SetSafetyTreeBlackboard("fan_state", fan_state_);
}

void TestSafetyBehaviorTree::AUXPowerServerCB(
  const SetBoolSrv::Request::SharedPtr & request, SetBoolSrv::Response::SharedPtr response)
{
  response->success = aux_power_success_;
  if (!aux_power_success_) {
    return;
  }
  aux_power_state_ = request->data;
  safety_manager_node_->SetSafetyTreeBlackboard("aux_state", aux_power_state_);
}

void TestSafetyBehaviorTree::EStopTriggerSrvCB(
  const TriggerSrv::Request::SharedPtr & /*request*/, TriggerSrv::Response::SharedPtr response)
{
  response->success = e_stop_trigger_success_;
  if (!e_stop_trigger_success_) {
    return;
  }
  e_stop_triggered_ = true;
  safety_manager_node_->SetSafetyTreeBlackboard("e_stop_state", true);
}

TEST_F(TestSafetyBehaviorTree, TurnOnFanAtStartup)
{
  const float fan_turn_off_timeout = 1.0;

  safety_manager_node_->SetSafetyTreeBlackboard("FAN_TURN_OFF_TIMEOUT", fan_turn_off_timeout);
  SetSafetyBlackboardDefaultStates();

  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_TRUE(fan_state_);

  // wait for automatic turn off of the fan
  std::this_thread::sleep_for(
    std::chrono::milliseconds(static_cast<unsigned>(fan_turn_off_timeout * 1000)));
  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_FALSE(fan_state_);
}

TEST_F(TestSafetyBehaviorTree, TurnOnFanCpuTemp)
{
  const float high_cpu_temp = 70.1;
  const float edge_cpu_temp = 59.9;

  SetSafetyBlackboardDefaultStates();

  // wait for automatic turn off of the fan
  std::this_thread::sleep_for(
    std::chrono::milliseconds(static_cast<unsigned>(kFanTurnOffTimeout * 1000)));
  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_FALSE(fan_state_);

  safety_manager_node_->SetSafetyTreeBlackboard("cpu_temp", high_cpu_temp);
  ASSERT_TRUE(SpinWhileRunning());

  EXPECT_TRUE(fan_state_);

  safety_manager_node_->SetSafetyTreeBlackboard("cpu_temp", edge_cpu_temp);
  // wait for automatic turn off of the fan
  std::this_thread::sleep_for(
    std::chrono::milliseconds(static_cast<unsigned>(kFanTurnOffTimeout * 1000)));
  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_FALSE(fan_state_);
}

TEST_F(TestSafetyBehaviorTree, TurnOnFanDriverTemp)
{
  const float high_driver_temp = 45.1;
  const float edge_driver_temp = 34.9;

  SetSafetyBlackboardDefaultStates();

  // wait for automatic turn off of the fan
  std::this_thread::sleep_for(
    std::chrono::milliseconds(static_cast<unsigned>(kFanTurnOffTimeout * 1000)));
  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_FALSE(fan_state_);

  safety_manager_node_->SetSafetyTreeBlackboard("driver_temp", high_driver_temp);
  ASSERT_TRUE(SpinWhileRunning());

  EXPECT_TRUE(fan_state_);

  safety_manager_node_->SetSafetyTreeBlackboard("driver_temp", edge_driver_temp);
  // wait for automatic turn off of the fan
  std::this_thread::sleep_for(
    std::chrono::milliseconds(static_cast<unsigned>(kFanTurnOffTimeout * 1000)));
  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_FALSE(fan_state_);
}

TEST_F(TestSafetyBehaviorTree, PowerSupplyHealthOvervoltage)
{
  SetSafetyBlackboardDefaultStates();
  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_FALSE(e_stop_triggered_);

  safety_manager_node_->SetSafetyTreeBlackboard(
    "battery_health", BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERVOLTAGE);

  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_TRUE(e_stop_triggered_);
}

TEST_F(TestSafetyBehaviorTree, PowerSupplyHealthDead)
{
  SetSafetyBlackboardDefaultStates();
  ASSERT_TRUE(SpinWhileRunning());

  safety_manager_node_->SetSafetyTreeBlackboard(
    "battery_health", BatteryStateMsg::POWER_SUPPLY_HEALTH_DEAD);

  // Don't check if SpinWhile Running returns true - safety tree will be halted and may not return
  // success.
  SpinWhileRunning();
  // Shutdown of the robot should be invoked so the shutdown tree status should change
  EXPECT_NE(BT::NodeStatus::IDLE, safety_manager_node_->GetShutdownTreeStatus());
}

TEST_F(TestSafetyBehaviorTree, PowerSupplyHealthOverheatTurnOnFan)
{
  SetSafetyBlackboardDefaultStates();

  // wait for automatic turn off of the fan
  std::this_thread::sleep_for(
    std::chrono::milliseconds(static_cast<unsigned>(kFanTurnOffTimeout * 1000)));
  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_FALSE(e_stop_triggered_);
  EXPECT_TRUE(aux_power_state_);
  EXPECT_FALSE(fan_state_);

  safety_manager_node_->SetSafetyTreeBlackboard(
    "battery_health", BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERHEAT);

  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_FALSE(e_stop_triggered_);
  EXPECT_TRUE(aux_power_state_);
  EXPECT_TRUE(fan_state_);

  safety_manager_node_->SetSafetyTreeBlackboard(
    "battery_health", BatteryStateMsg::POWER_SUPPLY_HEALTH_GOOD);

  // check if change of power supply health turns off the fan
  std::this_thread::sleep_for(
    std::chrono::milliseconds(static_cast<unsigned>(kFanTurnOffTimeout * 1000)));
  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_FALSE(fan_state_);
}

TEST_F(TestSafetyBehaviorTree, PowerSupplyHealthOverheatCriticalTemp)
{
  SetSafetyBlackboardDefaultStates();

  // wait for automatic turn off of the fan
  std::this_thread::sleep_for(
    std::chrono::milliseconds(static_cast<unsigned>(kFanTurnOffTimeout * 1000)));
  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_FALSE(e_stop_triggered_);
  EXPECT_TRUE(aux_power_state_);
  EXPECT_FALSE(fan_state_);

  safety_manager_node_->SetSafetyTreeBlackboard(
    "battery_health", BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERHEAT);
  safety_manager_node_->SetSafetyTreeBlackboard("bat_temp", kCriticalBatTemp);

  ASSERT_TRUE(SpinWhileRunning());
  EXPECT_TRUE(e_stop_triggered_);
  EXPECT_FALSE(aux_power_state_);
  EXPECT_TRUE(fan_state_);
}

TEST_F(TestSafetyBehaviorTree, CriticalTempEStopFails)
{
  SetSafetyBlackboardDefaultStates();
  e_stop_trigger_success_ = false;
  WaitForStartupFanOff();

  SetCriticalBatTemp();
  ASSERT_TRUE(SpinUntil([&]() { return !aux_power_state_ && fan_state_; }, kStepTimeout));
  EXPECT_FALSE(e_stop_triggered_);

  // Retried on the next ticks while the e-stop is still not triggered.
  e_stop_trigger_success_ = true;
  EXPECT_TRUE(SpinUntil([&]() { return e_stop_triggered_; }, kStepTimeout));
}

TEST_F(TestSafetyBehaviorTree, CriticalTempAuxFails)
{
  SetSafetyBlackboardDefaultStates();
  aux_power_success_ = false;
  WaitForStartupFanOff();

  SetCriticalBatTemp();
  ASSERT_TRUE(SpinUntil([&]() { return e_stop_triggered_ && fan_state_; }, kStepTimeout));
  EXPECT_TRUE(aux_power_state_);
}

TEST_F(TestSafetyBehaviorTree, CriticalTempEStopUnreachable)
{
  SetSafetyBlackboardDefaultStates();
  RemoveEStopTriggerServer();
  WaitForStartupFanOff();

  SetCriticalBatTemp();
  ASSERT_TRUE(SpinUntil([&]() { return !aux_power_state_ && fan_state_; }, kStepTimeout));
  EXPECT_FALSE(e_stop_triggered_);
}

TEST_F(TestSafetyBehaviorTree, CriticalTempEStopNoAnswer)
{
  SetSafetyBlackboardDefaultStates();
  RemoveEStopTriggerServer();
  // Takes the requests and never answers them, so each call runs into the response timeout.
  int silent_requests = 0;
  const auto silent_server = safety_manager_node_->create_service<TriggerSrv>(
    "hardware/e_stop_trigger",
    [&silent_requests](
      std::shared_ptr<rclcpp::Service<TriggerSrv>> /*service*/,
      std::shared_ptr<rmw_request_id_t> /*header*/,
      std::shared_ptr<TriggerSrv::Request> /*request*/) { silent_requests++; });
  WaitForStartupFanOff();

  SetCriticalBatTemp();
  // The e-stop call holds the following steps for the response timeout of the tree.
  ASSERT_TRUE(SpinUntil(
    [&]() { return !aux_power_state_ && fan_state_; },
    kStepTimeout + std::chrono::milliseconds(static_cast<int>(kResponseTimeout * 1000))));
  EXPECT_FALSE(e_stop_triggered_);
  // Otherwise the call failed as unreachable and the no-answer path did not run.
  EXPECT_GT(silent_requests, 0);
}

TEST_F(TestSafetyBehaviorTree, OvervoltageEStopFailsFanControlRuns)
{
  const float high_cpu_temp = 70.1;

  SetSafetyBlackboardDefaultStates();
  e_stop_trigger_success_ = false;
  WaitForStartupFanOff();

  safety_manager_node_->SetSafetyTreeBlackboard(
    "battery_health", BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERVOLTAGE);
  safety_manager_node_->SetSafetyTreeBlackboard("cpu_temp", high_cpu_temp);

  ASSERT_TRUE(SpinUntil([&]() { return fan_state_; }, kStepTimeout));
  EXPECT_FALSE(e_stop_triggered_);
}

// Pins the behaviour of the startup fan, which the old tree had too: a failure there does not keep
// the fan control from turning the fan on later.
TEST_F(TestSafetyBehaviorTree, StartupFanFailsHysteresisRuns)
{
  const float high_cpu_temp = 70.1;

  fan_success_ = false;
  SetSafetyBlackboardDefaultStates();
  safety_manager_node_->SetSafetyTreeBlackboard("cpu_temp", high_cpu_temp);

  // The startup call runs once, so a second rejection comes from the fan control.
  ASSERT_TRUE(SpinUntil([&]() { return fan_rejected_requests_ >= 2; }, kStepTimeout));
  EXPECT_FALSE(fan_state_);

  fan_success_ = true;
  EXPECT_TRUE(SpinUntil([&]() { return fan_state_; }, kStepTimeout));
}

// Pins the behaviour of the fan control, which the old tree had too: a failed switch does not
// restart FAN_TURN_OFF_TIMEOUT, while a successful one still keeps the fan on that long.
TEST_F(TestSafetyBehaviorTree, HysteresisEnableFanFailsRetriesNextTick)
{
  const float fan_turn_off_timeout = 3.0;
  const auto fan_turn_off_timeout_ms =
    std::chrono::milliseconds(static_cast<int>(fan_turn_off_timeout * 1000));
  const float high_cpu_temp = 70.1;

  safety_manager_node_->SetSafetyTreeBlackboard("FAN_TURN_OFF_TIMEOUT", fan_turn_off_timeout);
  SetSafetyBlackboardDefaultStates();
  // The startup fan goes on, then off once the timeout passed.
  ASSERT_TRUE(SpinUntil([&]() { return fan_state_; }, kStepTimeout));
  ASSERT_TRUE(SpinUntil([&]() { return !fan_state_; }, fan_turn_off_timeout_ms + kStepTimeout));
  // The tree reads the answer on its next tick and restarts the timeout then. Past the timeout
  // again, the next tick may switch the fan.
  SpinFor(std::chrono::milliseconds(300));
  std::this_thread::sleep_for(fan_turn_off_timeout_ms);

  const int rejected_before = fan_rejected_requests_;
  fan_success_ = false;
  safety_manager_node_->SetSafetyTreeBlackboard("cpu_temp", high_cpu_temp);
  ASSERT_TRUE(SpinUntil([&]() { return fan_rejected_requests_ > rejected_before; }, kStepTimeout));
  EXPECT_FALSE(fan_state_);

  // Well within the timeout, so only a retry on the next ticks turns the fan on.
  fan_success_ = true;
  ASSERT_TRUE(SpinUntil([&]() { return fan_state_; }, fan_turn_off_timeout_ms / 2));
  // The tree reads the answer on its next tick, and only then starts the timeout.
  SpinFor(std::chrono::milliseconds(300));

  safety_manager_node_->SetSafetyTreeBlackboard("cpu_temp", 0.0f);
  SpinFor(fan_turn_off_timeout_ms / 3);
  EXPECT_TRUE(fan_state_);
  EXPECT_TRUE(SpinUntil([&]() { return !fan_state_; }, fan_turn_off_timeout_ms + kStepTimeout));
}

TEST_F(TestSafetyBehaviorTree, PowerSupplyHealthOverheatFatalTemp)
{
  const float fatal_bat_temp = 62.1;

  SetSafetyBlackboardDefaultStates();

  safety_manager_node_->SetSafetyTreeBlackboard(
    "battery_health", BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERHEAT);
  safety_manager_node_->SetSafetyTreeBlackboard("bat_temp", fatal_bat_temp);

  // Don't check if SpinWhile Running returns true - safety tree will be halted and may not return
  // success.
  SpinWhileRunning();
  // Shutdown of the robot should be invoked so the shutdown tree status should change
  EXPECT_NE(BT::NodeStatus::IDLE, safety_manager_node_->GetShutdownTreeStatus());
}

TEST_F(TestSafetyBehaviorTree, PowerButtonDuringStartupWait)
{
  // Another namespace, so the e_stop_trigger service of the fixture does not end the wait.
  auto params = CreateTestParameters();
  params.push_back(rclcpp::Parameter("ros_communication_timeout.startup", 5.0));
  rclcpp::NodeOptions options;
  options.parameter_overrides(params);
  options.arguments({"--ros-args", "-r", "__ns:=/without_service"});
  auto node = std::make_shared<SafetyManagerNodeWrapper>("test_manager_without_service", options);
  node->GetFactory().addSubstitutionRule("ExecuteCommand", "AlwaysSuccess");
  node->GetFactory().addSubstitutionRule("ShutdownHostsFromFile", "AlwaysSuccess");

  auto io_state_pub = safety_manager_node_->create_publisher<IOStateMsg>(
    "/without_service/hardware/io_state",
    rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  IOStateMsg io_state;
  io_state.power_button = true;
  io_state_pub->publish(io_state);

  const auto start = std::chrono::steady_clock::now();
  node->Initialize();
  const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;

  // The press ends the wait with a shutdown, long before the 5 s timeout.
  EXPECT_LT(elapsed.count(), 4.0);
  EXPECT_NE(BT::NodeStatus::IDLE, node->GetShutdownTreeStatus());
  // ShutdownRobot shuts the context down; the fixture initializes a new one for each test.
  EXPECT_FALSE(rclcpp::ok());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
