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

#include <cstdint>
#include <memory>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>

#include "husarion_ugv_hardware_interfaces/robot_system/panther_system.hpp"
#include "husarion_ugv_hardware_interfaces/robot_system/robot_driver/roboteq_robot_driver.hpp"

#include "utils/allocation_counter.hpp"
#include "utils/system_test_utils.hpp"
#include "utils/test_constants.hpp"

class PantherSystemWrapper : public husarion_ugv_hardware_interfaces::PantherSystem
{
public:
  PantherSystemWrapper() : PantherSystem()
  {
    mock_robot_driver =
      std::make_shared<husarion_ugv_hardware_interfaces_test::MockRobotDriver::NiceMock>();
    mock_gpio_controller =
      std::make_shared<husarion_ugv_hardware_interfaces_test::MockGPIOController::NiceMock>();
    mock_e_stop = std::make_shared<husarion_ugv_hardware_interfaces_test::MockEStop::NiceMock>();

    e_stop_diagnostics = std::make_shared<husarion_ugv_hardware_interfaces::EStopDiagnostics>();
    e_stop_diagnostics->SetSource(husarion_ugv_hardware_interfaces::EStopLatchSource::RELEASED);
    ON_CALL(*mock_e_stop, GetDiagnostics()).WillByDefault(::testing::Return(e_stop_diagnostics));

    ON_CALL(
      *mock_robot_driver,
      GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::FRONT)))
      .WillByDefault(::testing::ReturnRef(default_driver_data));
    ON_CALL(
      *mock_robot_driver,
      GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::REAR)))
      .WillByDefault(::testing::ReturnRef(default_driver_data));
  }

  void DefineRobotDriver() override { robot_driver_ = mock_robot_driver; }
  void ConfigureGPIOController() override { gpio_controller_ = mock_gpio_controller; }
  void ConfigureEStop() override { e_stop_ = mock_e_stop; }

  void ReadCANopenSettingsDriverCANIDs() { PantherSystem::ReadCANopenSettingsDriverCANIDs(); }
  void UpdateHwStates() { PantherSystem::UpdateHwStates(); }
  bool UpdateMotorsStateDataTimedOut() { return PantherSystem::UpdateMotorsStateDataTimedOut(); }
  void UpdateDriverStateDataTimedOut() { PantherSystem::UpdateDriverStateDataTimedOut(); }

  void UpdateDriverStateMsg() { PantherSystem::UpdateDriverStateMsg(); }
  void UpdateFlagErrors() { PantherSystem::UpdateFlagErrors(); }
  void MotorTorqueEnable(const bool enable) { PantherSystem::MotorTorqueEnable(enable); }
  void AgeTorqueRequest()
  {
    diagnostics_state_.torque_request_ns =
      husarion_ugv_hardware_interfaces::EStopDiagnostics::SteadyNowNs() -
      std::chrono::nanoseconds(std::chrono::hours(1)).count();
  }
  void DiagnoseErrors(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    UpdateDriversDiagnosticData();
    PantherSystem::DiagnoseErrors(status);
  }
  void DiagnoseStatus(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    UpdateDriversDiagnosticData();
    PantherSystem::DiagnoseStatus(status);
  }
  std::vector<float> GetSpeedCommands() const { return PantherSystem::GetSpeedCommands(); }

  void SetIOState(const std::unordered_map<husarion_ugv_hardware_interfaces::GPIOPin, bool> & state)
  {
    system_ros_interface_->InitializeAndPublishIOStateMsg(state);
  }

  void SetHwCommandsVelocities(std::vector<double> & velocities)
  {
    hw_commands_velocities_[0] = velocities[0];
    hw_commands_velocities_[1] = velocities[1];
    hw_commands_velocities_[2] = velocities[2];
    hw_commands_velocities_[3] = velocities[3];
  }

  husarion_ugv_hardware_interfaces::CANopenSettings GetCANopenSettings()
  {
    return canopen_settings_;
  }
  std::vector<double> GetHwStatesPositions() { return hw_states_positions_; }
  std::vector<double> GetHwStatesVelocities() { return hw_states_velocities_; }
  std::vector<double> GetHwStatesEfforts() { return hw_states_efforts_; }

  std::shared_ptr<husarion_ugv_hardware_interfaces::RoboteqErrorFilter> GetRoboteqErrorFilter()
  {
    return roboteq_error_filter_;
  }

  std::shared_ptr<husarion_ugv_hardware_interfaces_test::MockRobotDriver::NiceMock>
    mock_robot_driver;
  std::shared_ptr<husarion_ugv_hardware_interfaces_test::MockGPIOController::NiceMock>
    mock_gpio_controller;
  std::shared_ptr<husarion_ugv_hardware_interfaces_test::MockEStop::NiceMock> mock_e_stop;
  std::shared_ptr<husarion_ugv_hardware_interfaces::EStopDiagnostics> e_stop_diagnostics;

private:
  husarion_ugv_hardware_interfaces::DriverData default_driver_data =
    husarion_ugv_hardware_interfaces::DriverData(
      husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
};

class TestPantherSystem : public ::testing::Test
{
public:
  TestPantherSystem()
  {
    husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

    panther_system_ = std::make_shared<PantherSystemWrapper>();

    hardware_info_ = husarion_ugv_hardware_interfaces_test::GenerateDefaultHardwareInfo();
    hardware_info_.hardware_parameters.emplace("front_driver_can_id", "1");
    hardware_info_.hardware_parameters.emplace("rear_driver_can_id", "2");

    panther_system_->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_));
    panther_system_->on_configure(rclcpp_lifecycle::State());
  }

  ~TestPantherSystem() { rclcpp::shutdown(); }

protected:
  std::shared_ptr<PantherSystemWrapper> panther_system_;
  hardware_interface::HardwareInfo hardware_info_;
};

TEST_F(TestPantherSystem, ReadCANopenSettingsDriverCANIDs)
{
  ASSERT_NO_THROW(panther_system_->ReadCANopenSettingsDriverCANIDs());

  const auto canopen_settings = panther_system_->GetCANopenSettings();

  EXPECT_EQ(canopen_settings.driver_can_ids.size(), 2);
  EXPECT_EQ(
    canopen_settings.driver_can_ids.at(husarion_ugv_hardware_interfaces::DriverNames::FRONT), 1);
  EXPECT_EQ(
    canopen_settings.driver_can_ids.at(husarion_ugv_hardware_interfaces::DriverNames::REAR), 2);
}

TEST_F(TestPantherSystem, UpdateHwStates)
{
  const std::int32_t fl_pos = 10;
  const std::int16_t fl_vel = 20;
  const std::int16_t fl_eff = 30;
  const std::int32_t fr_pos = 40;
  const std::int16_t fr_vel = 50;
  const std::int16_t fr_eff = 60;
  const std::int32_t rl_pos = 70;
  const std::int16_t rl_vel = 80;
  const std::int16_t rl_eff = 90;
  const std::int32_t rr_pos = 100;
  const std::int16_t rr_vel = 110;
  const std::int16_t rr_eff = 120;

  const auto fl_expected_pos = fl_pos * husarion_ugv_hardware_interfaces_test::kRbtqPosFbToRad;
  const auto fl_expected_vel = fl_vel *
                               husarion_ugv_hardware_interfaces_test::kRbtqVelFbToRadPerSec;
  const auto fl_expected_eff = fl_eff *
                               husarion_ugv_hardware_interfaces_test::kRbtqCurrentFbToNewtonMeters;
  const auto fr_expected_pos = fr_pos * husarion_ugv_hardware_interfaces_test::kRbtqPosFbToRad;
  const auto fr_expected_vel = fr_vel *
                               husarion_ugv_hardware_interfaces_test::kRbtqVelFbToRadPerSec;
  const auto fr_expected_eff = fr_eff *
                               husarion_ugv_hardware_interfaces_test::kRbtqCurrentFbToNewtonMeters;
  const auto rl_expected_pos = rl_pos * husarion_ugv_hardware_interfaces_test::kRbtqPosFbToRad;
  const auto rl_expected_vel = rl_vel *
                               husarion_ugv_hardware_interfaces_test::kRbtqVelFbToRadPerSec;
  const auto rl_expected_eff = rl_eff *
                               husarion_ugv_hardware_interfaces_test::kRbtqCurrentFbToNewtonMeters;
  const auto rr_expected_pos = rr_pos * husarion_ugv_hardware_interfaces_test::kRbtqPosFbToRad;
  const auto rr_expected_vel = rr_vel *
                               husarion_ugv_hardware_interfaces_test::kRbtqVelFbToRadPerSec;
  const auto rr_expected_eff = rr_eff *
                               husarion_ugv_hardware_interfaces_test::kRbtqCurrentFbToNewtonMeters;

  husarion_ugv_hardware_interfaces::MotorDriverState fl_motor_driver_state = {
    fl_pos, fl_vel, fl_eff, {0, 0}, {0, 0}};
  husarion_ugv_hardware_interfaces::MotorDriverState fr_motor_driver_state = {
    fr_pos, fr_vel, fr_eff, {0, 0}, {0, 0}};
  husarion_ugv_hardware_interfaces::MotorDriverState rl_motor_driver_state = {
    rl_pos, rl_vel, rl_eff, {0, 0}, {0, 0}};
  husarion_ugv_hardware_interfaces::MotorDriverState rr_motor_driver_state = {
    rr_pos, rr_vel, rr_eff, {0, 0}, {0, 0}};

  husarion_ugv_hardware_interfaces::DriverData front_roboteq_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  husarion_ugv_hardware_interfaces::DriverData rear_roboteq_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  // left - channel 2, right - channel 1
  front_roboteq_data.SetMotorsStates(fr_motor_driver_state, fl_motor_driver_state, false);
  rear_roboteq_data.SetMotorsStates(rr_motor_driver_state, rl_motor_driver_state, false);

  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::FRONT)))
    .WillOnce(::testing::ReturnRef(front_roboteq_data));
  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::REAR)))
    .WillOnce(::testing::ReturnRef(rear_roboteq_data));

  ASSERT_NO_THROW(panther_system_->UpdateHwStates());

  EXPECT_FLOAT_EQ(panther_system_->GetHwStatesPositions()[0], fl_expected_pos);
  EXPECT_FLOAT_EQ(panther_system_->GetHwStatesPositions()[1], fr_expected_pos);
  EXPECT_FLOAT_EQ(panther_system_->GetHwStatesPositions()[2], rl_expected_pos);
  EXPECT_FLOAT_EQ(panther_system_->GetHwStatesPositions()[3], rr_expected_pos);

  EXPECT_FLOAT_EQ(panther_system_->GetHwStatesVelocities()[0], fl_expected_vel);
  EXPECT_FLOAT_EQ(panther_system_->GetHwStatesVelocities()[1], fr_expected_vel);
  EXPECT_FLOAT_EQ(panther_system_->GetHwStatesVelocities()[2], rl_expected_vel);
  EXPECT_FLOAT_EQ(panther_system_->GetHwStatesVelocities()[3], rr_expected_vel);

  EXPECT_FLOAT_EQ(panther_system_->GetHwStatesEfforts()[0], fl_expected_eff);
  EXPECT_FLOAT_EQ(panther_system_->GetHwStatesEfforts()[1], fr_expected_eff);
  EXPECT_FLOAT_EQ(panther_system_->GetHwStatesEfforts()[2], rl_expected_eff);
  EXPECT_FLOAT_EQ(panther_system_->GetHwStatesEfforts()[3], rr_expected_eff);
}

TEST_F(TestPantherSystem, UpdateHwStatesDoesNotAllocate)
{
  using husarion_ugv_hardware_interfaces::DriverNames;
  using husarion_ugv_hardware_interfaces_test::CountAllocations;
  auto & robot_driver = *panther_system_->mock_robot_driver;

  const auto get_data = [&] {
    std::ignore = robot_driver.GetData(DriverNames::FRONT);
    std::ignore = robot_driver.GetData(DriverNames::REAR);
  };
  get_data();
  panther_system_->UpdateHwStates();

  // A mocked call may allocate inside gmock, so only allocations beyond the GetData calls count.
  const auto get_data_allocations = CountAllocations(get_data);
  EXPECT_EQ(CountAllocations([&] { panther_system_->UpdateHwStates(); }), get_data_allocations);
}

TEST_F(TestPantherSystem, UpdateMotorsStateDataTimedOut)
{
  husarion_ugv_hardware_interfaces::MotorDriverState motor_driver_state;

  husarion_ugv_hardware_interfaces::DriverData roboteq_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  roboteq_data.SetMotorsStates(motor_driver_state, motor_driver_state, true);

  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::FRONT)))
    .WillOnce(::testing::ReturnRef(roboteq_data));
  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::REAR)))
    .Times(0);

  panther_system_->UpdateMotorsStateDataTimedOut();

  auto error_map = panther_system_->GetRoboteqErrorFilter()->GetErrorMap();
  auto error = error_map.at(husarion_ugv_hardware_interfaces::error_filter_id_names.at(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::READ_PDO_MOTOR_STATES));

  EXPECT_TRUE(error);

  // check if reset error works
  roboteq_data.SetMotorsStates(motor_driver_state, motor_driver_state, false);

  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::FRONT)))
    .Times(1);
  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::REAR)))
    .Times(1);

  panther_system_->GetRoboteqErrorFilter()->SetClearErrorsFlag();
  panther_system_->UpdateMotorsStateDataTimedOut();

  error_map = panther_system_->GetRoboteqErrorFilter()->GetErrorMap();
  error = error_map.at(husarion_ugv_hardware_interfaces::error_filter_id_names.at(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::READ_PDO_MOTOR_STATES));

  EXPECT_FALSE(error);
}

TEST_F(TestPantherSystem, UpdateDriverStateMsg)
{
  // TODO requires subscribing to DriverState topic. Implement in the future or add abstraction for
  // system_ros_interface_
}

TEST_F(TestPantherSystem, UpdateFlagErrors)
{
  husarion_ugv_hardware_interfaces::DriverState driver_state;
  driver_state.fault_flags = 0b01;
  driver_state.script_flags = 0;
  driver_state.runtime_stat_flag_channel_1 = 0;
  driver_state.runtime_stat_flag_channel_2 = 0;

  husarion_ugv_hardware_interfaces::DriverData roboteq_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  roboteq_data.SetDriverState(driver_state, false);

  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::FRONT)))
    .Times(1);
  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::REAR)))
    .WillOnce(::testing::ReturnRef(roboteq_data));

  panther_system_->UpdateFlagErrors();

  auto error_map = panther_system_->GetRoboteqErrorFilter()->GetErrorMap();
  auto error = error_map.at(husarion_ugv_hardware_interfaces::error_filter_id_names.at(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::ROBOTEQ_DRIVER));

  EXPECT_TRUE(error);

  // check if reset error works
  driver_state.fault_flags = 0;
  roboteq_data.SetDriverState(driver_state, false);

  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::FRONT)))
    .Times(1);
  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::REAR)))
    .WillOnce(::testing::ReturnRef(roboteq_data));

  panther_system_->GetRoboteqErrorFilter()->SetClearErrorsFlag();
  panther_system_->UpdateFlagErrors();

  error_map = panther_system_->GetRoboteqErrorFilter()->GetErrorMap();
  error = error_map.at(husarion_ugv_hardware_interfaces::error_filter_id_names.at(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::ROBOTEQ_DRIVER));

  EXPECT_FALSE(error);
}

TEST_F(TestPantherSystem, UpdateDriverStateDataTimedOut)
{
  husarion_ugv_hardware_interfaces::DriverState driver_state;

  husarion_ugv_hardware_interfaces::DriverData roboteq_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  roboteq_data.SetDriverState(driver_state, true);

  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::FRONT)))
    .WillOnce(::testing::ReturnRef(roboteq_data));
  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::REAR)))
    .Times(0);

  panther_system_->UpdateDriverStateDataTimedOut();

  auto error_map = panther_system_->GetRoboteqErrorFilter()->GetErrorMap();
  auto error = error_map.at(husarion_ugv_hardware_interfaces::error_filter_id_names.at(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::READ_PDO_DRIVER_STATE));

  EXPECT_TRUE(error);

  // check if reset error works
  roboteq_data.SetDriverState(driver_state, false);

  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::FRONT)))
    .WillOnce(::testing::ReturnRef(roboteq_data));
  EXPECT_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::REAR)))
    .Times(1);

  panther_system_->GetRoboteqErrorFilter()->SetClearErrorsFlag();
  panther_system_->UpdateDriverStateDataTimedOut();

  error_map = panther_system_->GetRoboteqErrorFilter()->GetErrorMap();
  error = error_map.at(husarion_ugv_hardware_interfaces::error_filter_id_names.at(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::READ_PDO_DRIVER_STATE));

  EXPECT_FALSE(error);
}

TEST_F(TestPantherSystem, GetSpeedCommands)
{
  const auto fl_v = 0.1;
  const auto fr_v = 0.2;
  const auto rl_v = 0.3;
  const auto rr_v = 0.4;

  std::vector<double> velocities = {fl_v, fr_v, rl_v, rr_v};
  panther_system_->SetHwCommandsVelocities(velocities);
  const auto speed_cmd = panther_system_->GetSpeedCommands();

  ASSERT_EQ(speed_cmd.size(), 4);
  EXPECT_FLOAT_EQ(speed_cmd[0], fl_v);
  EXPECT_FLOAT_EQ(speed_cmd[1], fr_v);
  EXPECT_FLOAT_EQ(speed_cmd[2], rl_v);
  EXPECT_FLOAT_EQ(speed_cmd[3], rr_v);
}

TEST_F(TestPantherSystem, DiagnoseStatus)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;

  husarion_ugv_hardware_interfaces::DriverData front_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  husarion_ugv_hardware_interfaces::DriverData rear_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  // left - channel 2, right - channel 1
  front_data.SetMotorsStates({0, 0, 10, {0, 0}, {0, 0}}, {0, 0, 20, {0, 0}, {0, 0}}, false);
  rear_data.SetMotorsStates({0, 0, 30, {0, 0}, {0, 0}}, {0, 0, 40, {0, 0}, {0, 0}}, false);
  front_data.SetDriverState(MakeDriverState(40), false);
  rear_data.SetDriverState(MakeDriverState(80), false);
  ON_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::FRONT)))
    .WillByDefault(::testing::ReturnRef(front_data));
  ON_CALL(
    *panther_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::REAR)))
    .WillByDefault(::testing::ReturnRef(rear_data));

  diagnostic_updater::DiagnosticStatusWrapper status;
  panther_system_->DiagnoseStatus(status);

  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_THAT(status.message, ::testing::HasSubstr("Rear driver heatsink"));
  EXPECT_FLOAT_EQ(1.5, std::stof(GetDiagnosticValue(status, "Front driver battery current (A)")));
  EXPECT_FLOAT_EQ(1.0, std::stof(GetDiagnosticValue(status, "Motor current front right (A)")));
  EXPECT_FLOAT_EQ(2.0, std::stof(GetDiagnosticValue(status, "Motor current front left (A)")));
  EXPECT_FLOAT_EQ(3.0, std::stof(GetDiagnosticValue(status, "Motor current rear right (A)")));
  EXPECT_FLOAT_EQ(4.0, std::stof(GetDiagnosticValue(status, "Motor current rear left (A)")));

  // The IO lines show up once their state is known.
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor power"));

  rear_data.SetDriverState(MakeDriverState(74), false);
  panther_system_->SetIOState(
    {{husarion_ugv_hardware_interfaces::GPIOPin::VMOT_ON, true},
     {husarion_ugv_hardware_interfaces::GPIOPin::CHRG_SENSE, false},
     {husarion_ugv_hardware_interfaces::GPIOPin::AUX_PW_EN, true},
     {husarion_ugv_hardware_interfaces::GPIOPin::FAN_SW, false}});
  status.clearSummary();
  status.values.clear();
  panther_system_->DiagnoseStatus(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("Panther system status monitoring.", status.message);
  EXPECT_EQ("on", GetDiagnosticValue(status, "Motor power"));
  EXPECT_EQ("no", GetDiagnosticValue(status, "Charger connected"));
  EXPECT_EQ("on", GetDiagnosticValue(status, "Aux power"));
  EXPECT_EQ("off", GetDiagnosticValue(status, "Fan"));
}

namespace
{
constexpr std::uint8_t kEmergencyStopFault = 0b00010000;
constexpr std::uint8_t kSafetyStopActive = 0b00001000;
// A runtime flag bit without a name, which the Roboteq raises with the emergency stop.
constexpr std::uint8_t kUnnamedRuntimeFlag = 0b10000000;

husarion_ugv_hardware_interfaces::DriverState MakeParkedDriverState(const bool emergency_stop)
{
  auto state = husarion_ugv_hardware_interfaces_test::MakeDriverState(
    40, emergency_stop ? kEmergencyStopFault : 0,
    kSafetyStopActive | (emergency_stop ? kUnnamedRuntimeFlag : 0));
  state.runtime_stat_flag_channel_2 = state.runtime_stat_flag_channel_1;
  return state;
}
}  // namespace

TEST_F(TestPantherSystem, DiagnoseErrorsTorqueToggleWithTheEStopLatchedEndsOK)
{
  using husarion_ugv_hardware_interfaces::DriverNames;
  using husarion_ugv_hardware_interfaces::EStopLatchSource;
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;

  husarion_ugv_hardware_interfaces::DriverData front_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  husarion_ugv_hardware_interfaces::DriverData rear_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  front_data.SetDriverState(MakeParkedDriverState(false), false);
  rear_data.SetDriverState(MakeParkedDriverState(false), false);
  ON_CALL(*panther_system_->mock_robot_driver, GetData(::testing::Eq(DriverNames::FRONT)))
    .WillByDefault(::testing::ReturnRef(front_data));
  ON_CALL(*panther_system_->mock_robot_driver, GetData(::testing::Eq(DriverNames::REAR)))
    .WillByDefault(::testing::ReturnRef(rear_data));
  ON_CALL(*panther_system_->mock_e_stop, ReadEStopState()).WillByDefault(::testing::Return(true));
  panther_system_->e_stop_diagnostics->SetSource(EStopLatchSource::STARTUP);

  const auto diagnose = [this]() {
    diagnostic_updater::DiagnosticStatusWrapper status;
    panther_system_->UpdateFlagErrors();
    panther_system_->DiagnoseErrors(status);
    return diagnostic_msgs::msg::DiagnosticStatus(status);
  };
  const auto expect_held_by_the_e_stop = [](const diagnostic_msgs::msg::DiagnosticStatus & status) {
    for (const auto & motor :
         {"Front driver: front right motor", "Front driver: front left motor",
          "Rear driver: rear right motor", "Rear driver: rear left motor"}) {
      EXPECT_EQ("safety stop (held by the e-stop)", GetDiagnosticValue(status, motor)) << motor;
    }
  };

  auto status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  expect_held_by_the_e_stop(status);

  panther_system_->MotorTorqueEnable(false);
  front_data.SetDriverState(MakeParkedDriverState(true), false);
  rear_data.SetDriverState(MakeParkedDriverState(true), false);
  status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("Motor torque disabled on request.", status.message);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));

  // The fault flags of both drivers are still the ones from before the enable.
  panther_system_->MotorTorqueEnable(true);
  status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("Motor torque disabled on request.", status.message);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));

  // The front driver released its emergency stop first.
  front_data.SetDriverState(MakeParkedDriverState(false), false);
  status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Front driver warning: motor torque"));
  EXPECT_EQ("disabled on request", GetDiagnosticValue(status, "Rear driver warning: motor torque"));
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));

  rear_data.SetDriverState(MakeParkedDriverState(false), false);
  status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("No error detected.", status.message);
  expect_held_by_the_e_stop(status);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));

  // Once the torque is on, an emergency stop on one driver is a fault again.
  rear_data.SetDriverState(MakeParkedDriverState(true), false);
  status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ(
    "True",
    GetDiagnosticValue(status, "Rear driver error: fault_flag.emergency_stop (torque disabled)"));
  EXPECT_EQ("True", GetDiagnosticValue(status, "Motor controller fault"));
}

TEST_F(TestPantherSystem, DiagnoseErrorsTorqueDisableConfirmedByOneDriverOnlyExpires)
{
  using husarion_ugv_hardware_interfaces::DriverNames;
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;

  husarion_ugv_hardware_interfaces::DriverData front_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  husarion_ugv_hardware_interfaces::DriverData rear_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  front_data.SetDriverState(MakeParkedDriverState(false), false);
  rear_data.SetDriverState(MakeParkedDriverState(false), false);
  ON_CALL(*panther_system_->mock_robot_driver, GetData(::testing::Eq(DriverNames::FRONT)))
    .WillByDefault(::testing::ReturnRef(front_data));
  ON_CALL(*panther_system_->mock_robot_driver, GetData(::testing::Eq(DriverNames::REAR)))
    .WillByDefault(::testing::ReturnRef(rear_data));
  ON_CALL(*panther_system_->mock_e_stop, ReadEStopState()).WillByDefault(::testing::Return(true));

  const auto diagnose = [this]() {
    diagnostic_updater::DiagnosticStatusWrapper status;
    panther_system_->UpdateFlagErrors();
    panther_system_->DiagnoseErrors(status);
    return diagnostic_msgs::msg::DiagnosticStatus(status);
  };

  // The disable reached the front driver only.
  panther_system_->MotorTorqueEnable(false);
  front_data.SetDriverState(MakeParkedDriverState(true), false);
  auto status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);

  // Without the rear driver's confirmation the request expires, and the front driver's emergency
  // stop is a fault.
  panther_system_->AgeTorqueRequest();
  status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("True", GetDiagnosticValue(status, "Motor controller fault"));
}

TEST_F(TestPantherSystem, DiagnoseErrorsDriverFaultDuringATorqueToggleIsAnError)
{
  using husarion_ugv_hardware_interfaces::DriverNames;
  using husarion_ugv_hardware_interfaces::EStopLatchSource;
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  constexpr std::uint8_t kOverheatFault = 0b00000001;

  husarion_ugv_hardware_interfaces::DriverData front_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  husarion_ugv_hardware_interfaces::DriverData rear_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  front_data.SetDriverState(MakeParkedDriverState(true), false);
  rear_data.SetDriverState(MakeParkedDriverState(true), false);
  ON_CALL(*panther_system_->mock_robot_driver, GetData(::testing::Eq(DriverNames::FRONT)))
    .WillByDefault(::testing::ReturnRef(front_data));
  ON_CALL(*panther_system_->mock_robot_driver, GetData(::testing::Eq(DriverNames::REAR)))
    .WillByDefault(::testing::ReturnRef(rear_data));
  ON_CALL(*panther_system_->mock_e_stop, ReadEStopState()).WillByDefault(::testing::Return(true));
  panther_system_->e_stop_diagnostics->SetSource(EStopLatchSource::STARTUP);

  panther_system_->MotorTorqueEnable(false);
  auto state = MakeParkedDriverState(true);
  state.fault_flags |= kOverheatFault;
  rear_data.SetDriverState(state, false);
  panther_system_->UpdateFlagErrors();

  diagnostic_updater::DiagnosticStatusWrapper status;
  panther_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("True", GetDiagnosticValue(status, "Rear driver error: fault_flag.overheat"));
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Front driver error: fault_flag.overheat"));

  // A fault that is still there once the torque enable completed latches again.
  panther_system_->MotorTorqueEnable(true);
  front_data.SetDriverState(MakeParkedDriverState(false), false);
  state = MakeParkedDriverState(false);
  state.fault_flags |= kOverheatFault;
  rear_data.SetDriverState(state, false);
  panther_system_->UpdateFlagErrors();
  status.clearSummary();
  status.values.clear();
  panther_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("True", GetDiagnosticValue(status, "Rear driver error: fault_flag.overheat"));
  EXPECT_EQ("True", GetDiagnosticValue(status, "Motor controller fault"));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  const auto result = RUN_ALL_TESTS();
  return result;
}
