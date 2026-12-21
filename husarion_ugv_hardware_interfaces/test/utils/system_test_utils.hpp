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

#ifndef HUSARION_UGV_HARDWARE_INTERFACES_TEST_UTILS_SYSTEM_TEST_UTILS_HPP_
#define HUSARION_UGV_HARDWARE_INTERFACES_TEST_UTILS_SYSTEM_TEST_UTILS_HPP_

#include <cstdint>
#include <future>
#include <memory>
#include <string>

#include <gmock/gmock.h>

#include <diagnostic_updater/diagnostic_status_wrapper.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <rclcpp/rclcpp.hpp>

#include "husarion_ugv_hardware_interfaces/robot_system/gpio/gpio_controller.hpp"
#include "husarion_ugv_hardware_interfaces/robot_system/robot_driver/driver.hpp"
#include "husarion_ugv_hardware_interfaces/robot_system/robot_driver/robot_driver.hpp"
#include "husarion_ugv_hardware_interfaces/robot_system/system_e_stop.hpp"

#include "utils/mock_driver.hpp"

namespace husarion_ugv_hardware_interfaces_test
{

/**
 * @brief rclcpp::init for tests that call the Diagnose* tasks themselves. The diagnostic updater
 * would run them on the ROS interface's executor thread too, where they read driver samples the
 * test body owns and changes, or has already destroyed. An hour-long period keeps it from firing.
 */
inline void InitWithoutPeriodicDiagnostics()
{
  const char * argv[] = {"test", "--ros-args", "-p", "diagnostic_updater.period:=3600.0"};
  rclcpp::init(4, argv);
}

inline hardware_interface::HardwareComponentInterfaceParams MakeHardwareComponentParams(
  const hardware_interface::HardwareInfo & hardware_info)
{
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info = hardware_info;
  return params;
}

class MockRobotDriver : public husarion_ugv_hardware_interfaces::RobotDriverInterface
{
public:
  MOCK_METHOD(void, Initialize, (), (override));
  MOCK_METHOD(void, Deinitialize, (), (override));
  MOCK_METHOD(void, Activate, (), (override));
  MOCK_METHOD(void, UpdateCommunicationState, (), (override));
  MOCK_METHOD(void, UpdateMotorsState, (), (override));
  MOCK_METHOD(void, UpdateDriversState, (), (override));
  MOCK_METHOD(
    const husarion_ugv_hardware_interfaces::DriverData &, GetData,
    (const husarion_ugv_hardware_interfaces::DriverNames), (override));
  MOCK_METHOD(void, SendSpeedCommands, (const std::vector<float> &), (override));
  MOCK_METHOD(void, TurnOnEStop, (), (override));
  MOCK_METHOD(void, TurnOffEStop, (), (override));
  MOCK_METHOD(void, AttemptErrorFlagReset, (), (override));
  MOCK_METHOD(bool, CommunicationError, (), (override));

  using NiceMock = testing::NiceMock<MockRobotDriver>;
};

class MockGPIODriver : public husarion_ugv_hardware_interfaces::GPIODriverInterface
{
public:
  MOCK_METHOD(void, GPIOMonitorEnable, (const bool, const unsigned, const int), (override));
  MOCK_METHOD(void, GPIOMonitorDisable, (), (override));
  MOCK_METHOD(
    void, ConfigureEdgeEventCallback,
    (const std::function<void(const husarion_ugv_hardware_interfaces::GPIOInfo &)> &), (override));
  MOCK_METHOD(
    void, ChangePinDirection,
    (const husarion_ugv_hardware_interfaces::GPIOPin, const gpiod::line::direction), (override));
  MOCK_METHOD(
    bool, IsPinAvailable, (const husarion_ugv_hardware_interfaces::GPIOPin), (const, override));
  MOCK_METHOD(bool, IsPinActive, (const husarion_ugv_hardware_interfaces::GPIOPin), (override));
  MOCK_METHOD(
    bool, SetPinValue,
    (const husarion_ugv_hardware_interfaces::GPIOPin, const bool,
     const std::chrono::milliseconds & pin_validation_wait_time),
    (override));

  using NiceMock = testing::NiceMock<MockGPIODriver>;
};

class MockGPIOController : public husarion_ugv_hardware_interfaces::GPIOControllerInterface
{
public:
  MockGPIOController() : GPIOControllerInterface()
  {
    mock_gpio_driver_ = std::make_shared<::testing::NiceMock<MockGPIODriver>>();
    gpio_driver_ = mock_gpio_driver_;
  }

  MOCK_METHOD(void, Start, (), (override));
  MOCK_METHOD(void, EStopTrigger, (), (override));
  MOCK_METHOD(void, EStopReset, (), (override));
  MOCK_METHOD(void, InterruptEStopReset, (), (override));
  MOCK_METHOD(void, KickWatchdog, (), (override));
  MOCK_METHOD(void, ClearEStopResetInterrupt, (), (override));
  MOCK_METHOD(bool, MotorPowerEnable, (const bool), (override));
  MOCK_METHOD(bool, FanEnable, (const bool), (override));
  MOCK_METHOD(bool, AUXPowerEnable, (const bool), (override));
  MOCK_METHOD(bool, DigitalPowerEnable, (const bool), (override));
  MOCK_METHOD(bool, ChargerEnable, (const bool), (override));
  MOCK_METHOD(bool, LEDControlEnable, (const bool), (override));
  MOCK_METHOD(
    (std::unordered_map<husarion_ugv_hardware_interfaces::GPIOPin, bool>),
    QueryControlInterfaceIOStates, (), (const, override));

  ::testing::NiceMock<MockGPIODriver> & GetMockGPIODriver() { return *mock_gpio_driver_; }

  using NiceMock = testing::NiceMock<MockGPIOController>;

private:
  std::shared_ptr<::testing::NiceMock<MockGPIODriver>> mock_gpio_driver_;
};

class MockEStop : public husarion_ugv_hardware_interfaces::EStopInterface
{
public:
  MockEStop() : EStopInterface() {}

  MOCK_METHOD(bool, ReadEStopState, (), (override));
  MOCK_METHOD(void, TriggerEStop, (), (override));
  MOCK_METHOD(void, ResetEStop, (), (override));
  MOCK_METHOD(void, Close, (), (override));
  MOCK_METHOD(bool, TriggerEStopFromUVP, (), (override));
  MOCK_METHOD(bool, TriggerEStopFromCharger, (), (override));
  MOCK_METHOD(
    std::shared_ptr<husarion_ugv_hardware_interfaces::EStopDiagnostics>, GetDiagnostics, (),
    (const, override));

  using NiceMock = testing::NiceMock<MockEStop>;
};

hardware_interface::HardwareInfo GenerateDefaultHardwareInfo()
{
  hardware_interface::HardwareInfo hardware_info;
  hardware_info.name = "test";
  hardware_info.type = "system";
  hardware_info.hardware_plugin_name = "UGVSystem";

  hardware_interface::InterfaceInfo vel_command_interface;
  vel_command_interface.name = "velocity";
  hardware_interface::InterfaceInfo pos_state_interface;
  pos_state_interface.name = "position";
  hardware_interface::InterfaceInfo vel_state_interface;
  vel_state_interface.name = "velocity";
  hardware_interface::InterfaceInfo eff_state_interface;
  eff_state_interface.name = "effort";

  hardware_interface::ComponentInfo wheel_joint;
  wheel_joint.command_interfaces = {vel_command_interface};
  wheel_joint.state_interfaces = {pos_state_interface, vel_state_interface, eff_state_interface};

  auto fl_wheel_joint = wheel_joint;
  fl_wheel_joint.name = "fl_wheel_joint";
  auto fr_wheel_joint = wheel_joint;
  fr_wheel_joint.name = "fr_wheel_joint";
  auto rl_wheel_joint = wheel_joint;
  rl_wheel_joint.name = "rl_wheel_joint";
  auto rr_wheel_joint = wheel_joint;
  rr_wheel_joint.name = "rr_wheel_joint";

  hardware_info.joints = {fl_wheel_joint, fr_wheel_joint, rl_wheel_joint, rr_wheel_joint};

  std::unordered_map<std::string, std::string> hardware_paremeters = {
    // drivetrain settings
    {"motor_torque_constant", "0.11"},
    {"gear_ratio", "30.08"},
    {"gearbox_efficiency", "0.75"},
    {"encoder_resolution", "1600"},
    {"max_rpm_motor_speed", "3600.0"},

    // CANopen settings
    {"can_interface_name", "robot_can"},
    {"master_can_id", "3"},
    {"pdo_motor_states_timeout_ms", "15"},
    {"pdo_driver_state_timeout_ms", "75"},
    {"sdo_operation_timeout_ms", "100"},

    // Driver states update frequency
    {"driver_states_update_frequency", "20.0"},

    // Roboteq initialization and activation attempts
    {"max_roboteq_initialization_attempts", "1"},
    {"max_roboteq_activation_attempts", "1"},

    // Roboteq error filter params
    {"max_write_pdo_cmds_errors_count", "1"},
    {"max_read_pdo_motor_states_errors_count", "1"},
    {"max_read_pdo_driver_state_errors_count", "1"},
  };

  hardware_info.hardware_parameters = hardware_paremeters;

  return hardware_info;
}

inline std::string GetDiagnosticValue(
  const diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key)
{
  for (const auto & kv : status.values) {
    if (kv.key == key) {
      return kv.value;
    }
  }
  return "<missing>";
}

inline husarion_ugv_hardware_interfaces::DriverState MakeDriverState(
  const std::int16_t heatsink_temp, const std::uint8_t fault_flags = 0,
  const std::uint8_t runtime_flags_channel_1 = 0)
{
  husarion_ugv_hardware_interfaces::DriverState state{};
  state.fault_flags = fault_flags;
  state.runtime_stat_flag_channel_1 = runtime_flags_channel_1;
  state.battery_current_1 = 12;
  state.battery_current_2 = 3;
  state.battery_voltage = 400;
  state.mcu_temp = 30;
  state.heatsink_temp = heatsink_temp;
  return state;
}

}  // namespace husarion_ugv_hardware_interfaces_test

#endif  // HUSARION_UGV_HARDWARE_INTERFACES_TEST_UTILS_SYSTEM_TEST_UTILS_HPP_
