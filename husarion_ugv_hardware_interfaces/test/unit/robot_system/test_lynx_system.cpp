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

#include <sys/sysinfo.h>

#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>

#include "husarion_ugv_hardware_interfaces/robot_system/lynx_system.hpp"
#include "husarion_ugv_hardware_interfaces/robot_system/robot_driver/roboteq_robot_driver.hpp"

#include "utils/allocation_counter.hpp"
#include "utils/system_test_utils.hpp"
#include "utils/test_constants.hpp"

class LynxSystemWrapper : public husarion_ugv_hardware_interfaces::LynxSystem
{
public:
  LynxSystemWrapper() : LynxSystem()
  {
    mock_robot_driver =
      std::make_shared<husarion_ugv_hardware_interfaces_test::MockRobotDriver::NiceMock>();
    mock_gpio_controller =
      std::make_shared<husarion_ugv_hardware_interfaces_test::MockGPIOController::NiceMock>();
    mock_e_stop = std::make_shared<husarion_ugv_hardware_interfaces_test::MockEStop::NiceMock>();

    e_stop_diagnostics = std::make_shared<husarion_ugv_hardware_interfaces::EStopDiagnostics>();
    e_stop_diagnostics->SetSource(husarion_ugv_hardware_interfaces::EStopLatchSource::RELEASED);
    ON_CALL(*mock_e_stop, GetDiagnostics()).WillByDefault(::testing::Return(e_stop_diagnostics));
    SetChargerConnected(false);
    ON_CALL(mock_gpio_controller->GetMockGPIODriver(), ConfigureEdgeEventCallback(::testing::_))
      .WillByDefault(::testing::SaveArg<0>(&gpio_event_callback));
  }

  // An edge of the CHRG_SENSE line, as the GPIO monitor reports it.
  void ChargerEdge(const bool connected)
  {
    husarion_ugv_hardware_interfaces::GPIOInfo info{
      husarion_ugv_hardware_interfaces::GPIOPin::CHRG_SENSE, gpiod::line::direction::INPUT};
    info.value = connected ? gpiod::line::value::ACTIVE : gpiod::line::value::INACTIVE;
    gpio_event_callback(info);
  }

  void UpdateEStopState() { LynxSystem::UpdateEStopState(); }
  void DiagnoseEStop(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    LynxSystem::DiagnoseEStop(status);
  }

  std::function<void(const husarion_ugv_hardware_interfaces::GPIOInfo &)> gpio_event_callback;

  void SetChargerConnected(const bool connected)
  {
    ON_CALL(*mock_gpio_controller, QueryControlInterfaceIOStates())
      .WillByDefault(
        ::testing::Return(std::unordered_map<husarion_ugv_hardware_interfaces::GPIOPin, bool>{
          {husarion_ugv_hardware_interfaces::GPIOPin::CHRG_SENSE, connected}}));
  }

  void DefineRobotDriver() override { robot_driver_ = mock_robot_driver; }
  void ConfigureGPIOController() override { gpio_controller_ = mock_gpio_controller; }
  void ConfigureEStop() override { e_stop_ = mock_e_stop; }

  void ReadCANopenSettingsDriverCANIDs() { LynxSystem::ReadCANopenSettingsDriverCANIDs(); }
  void UpdateHwStates() { LynxSystem::UpdateHwStates(); }
  bool UpdateMotorsStateDataTimedOut() { return LynxSystem::UpdateMotorsStateDataTimedOut(); }
  void UpdateDriverStateDataTimedOut() { LynxSystem::UpdateDriverStateDataTimedOut(); }

  void UpdateDriverStateMsg() { LynxSystem::UpdateDriverStateMsg(); }
  void UpdateFlagErrors() { LynxSystem::UpdateFlagErrors(); }
  void MotorTorqueEnable(const bool enable) { LynxSystem::MotorTorqueEnable(enable); }
  void AgeTorqueRequest()
  {
    diagnostics_state_.torque_request_ns =
      husarion_ugv_hardware_interfaces::EStopDiagnostics::SteadyNowNs() -
      std::chrono::nanoseconds(std::chrono::hours(1)).count();
  }
  void ResetEStop() { LynxSystem::ResetEStop(); }
  void UpdateDriversDiagnosticData() { LynxSystem::UpdateDriversDiagnosticData(); }
  std::vector<DriverDiagnosticData> GetDriversDiagnosticData()
  {
    return LynxSystem::GetDriversDiagnosticData();
  }
  std::mutex & DriversDiagnosticDataMutex() { return drivers_diagnostic_data_mtx_; }
  void MarkRelatchAfterRefusedReset() { LynxSystem::MarkRelatchAfterRefusedReset(); }
  void DiagnoseErrors(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    UpdateDriversDiagnosticData();
    LynxSystem::DiagnoseErrors(status);
  }
  void DiagnoseStatus(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    UpdateDriversDiagnosticData();
    LynxSystem::DiagnoseStatus(status);
  }
  std::vector<float> GetSpeedCommands() const { return LynxSystem::GetSpeedCommands(); }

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
  unsigned GetGPIOWatchdogSchedPriority() const { return gpio_watchdog_sched_priority_; }
  unsigned GetGPIOMonitorSchedPriority() const { return gpio_monitor_sched_priority_; }
  int GetGPIOWatchdogCPU() const { return gpio_watchdog_cpu_; }
  int GetGPIOMonitorCPU() const { return gpio_monitor_cpu_; }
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
};

class TestLynxSystem : public ::testing::Test
{
public:
  TestLynxSystem()
  {
    husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

    lynx_system_ = std::make_shared<LynxSystemWrapper>();

    hardware_info_ = husarion_ugv_hardware_interfaces_test::GenerateDefaultHardwareInfo();
    hardware_info_.hardware_parameters.emplace("driver_can_id", "1");

    lynx_system_->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_));
    lynx_system_->on_configure(rclcpp_lifecycle::State());
  }

  ~TestLynxSystem() { rclcpp::shutdown(); }

protected:
  std::shared_ptr<LynxSystemWrapper> lynx_system_;
  hardware_interface::HardwareInfo hardware_info_;
};

TEST_F(TestLynxSystem, PeriodicDiagnosticsAreOff)
{
  auto probe = std::make_shared<rclcpp::Node>("probe_lynx_diagnostics_period");
  auto client = std::make_shared<rclcpp::SyncParametersClient>(probe, "hardware_controller");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
  EXPECT_DOUBLE_EQ(3600.0, client->get_parameter<double>("diagnostic_updater.period"));
}

TEST_F(TestLynxSystem, ReadCANopenSettingsDriverCANIDs)
{
  ASSERT_NO_THROW(lynx_system_->ReadCANopenSettingsDriverCANIDs());

  const auto canopen_settings = lynx_system_->GetCANopenSettings();

  EXPECT_EQ(canopen_settings.driver_can_ids.size(), 1);
  EXPECT_EQ(
    canopen_settings.driver_can_ids.at(husarion_ugv_hardware_interfaces::DriverNames::DEFAULT), 1);
}

TEST_F(TestLynxSystem, RTThreadPrioritiesDefault)
{
  const auto canopen_settings = lynx_system_->GetCANopenSettings();

  EXPECT_EQ(canopen_settings.configure_thread_sched_priority, 0u);
  EXPECT_EQ(canopen_settings.canopen_thread_sched_priority, 70u);
  EXPECT_EQ(canopen_settings.rpdo_dispatch_sched_priority, 65u);
  EXPECT_EQ(lynx_system_->GetGPIOWatchdogSchedPriority(), 60u);
  EXPECT_EQ(lynx_system_->GetGPIOMonitorSchedPriority(), 60u);
}

TEST_F(TestLynxSystem, RTThreadPrioritiesZero)
{
  // 0 leaves the configuring thread alone and turns off the RPDO and monitor threads' own priority.
  // The CANopen and watchdog threads must stay above the control loop, so 0 falls back to the
  // default for them.
  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["configure_thread_priority"] = "0";
  hardware_info.hardware_parameters["canopen_thread_priority"] = "0";
  hardware_info.hardware_parameters["rpdo_dispatch_priority"] = "0";
  hardware_info.hardware_parameters["gpio_watchdog_priority"] = "0";
  hardware_info.hardware_parameters["gpio_monitor_priority"] = "0";

  auto lynx_system = std::make_shared<LynxSystemWrapper>();
  ASSERT_EQ(
    lynx_system->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
    hardware_interface::CallbackReturn::SUCCESS);

  const auto canopen_settings = lynx_system->GetCANopenSettings();
  EXPECT_EQ(canopen_settings.configure_thread_sched_priority, 0u);
  EXPECT_EQ(canopen_settings.canopen_thread_sched_priority, 70u);
  EXPECT_EQ(canopen_settings.rpdo_dispatch_sched_priority, 0u);
  EXPECT_EQ(lynx_system->GetGPIOWatchdogSchedPriority(), 60u);
  EXPECT_EQ(lynx_system->GetGPIOMonitorSchedPriority(), 0u);
}

TEST_F(TestLynxSystem, RTThreadPrioritiesFromParameters)
{
  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["configure_thread_priority"] = "45";
  hardware_info.hardware_parameters["canopen_thread_priority"] = "80";
  hardware_info.hardware_parameters["rpdo_dispatch_priority"] = "75";
  hardware_info.hardware_parameters["gpio_watchdog_priority"] = "62";
  hardware_info.hardware_parameters["gpio_monitor_priority"] = "55";

  auto lynx_system = std::make_shared<LynxSystemWrapper>();
  ASSERT_EQ(
    lynx_system->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
    hardware_interface::CallbackReturn::SUCCESS);

  const auto canopen_settings = lynx_system->GetCANopenSettings();
  EXPECT_EQ(canopen_settings.configure_thread_sched_priority, 45u);
  EXPECT_EQ(canopen_settings.canopen_thread_sched_priority, 80u);
  EXPECT_EQ(canopen_settings.rpdo_dispatch_sched_priority, 75u);
  EXPECT_EQ(lynx_system->GetGPIOWatchdogSchedPriority(), 62u);
  EXPECT_EQ(lynx_system->GetGPIOMonitorSchedPriority(), 55u);
}

TEST_F(TestLynxSystem, RTThreadPrioritiesInvalidFallBackToDefault)
{
  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["canopen_thread_priority"] = "99";
  hardware_info.hardware_parameters["rpdo_dispatch_priority"] = "100";
  hardware_info.hardware_parameters["gpio_watchdog_priority"] = "-1";
  hardware_info.hardware_parameters["gpio_monitor_priority"] = "high";

  auto lynx_system = std::make_shared<LynxSystemWrapper>();
  ASSERT_EQ(
    lynx_system->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
    hardware_interface::CallbackReturn::SUCCESS);

  const auto canopen_settings = lynx_system->GetCANopenSettings();
  EXPECT_EQ(canopen_settings.canopen_thread_sched_priority, 70u);
  EXPECT_EQ(canopen_settings.rpdo_dispatch_sched_priority, 65u);
  EXPECT_EQ(lynx_system->GetGPIOWatchdogSchedPriority(), 60u);
  EXPECT_EQ(lynx_system->GetGPIOMonitorSchedPriority(), 60u);
}

TEST_F(TestLynxSystem, RTThreadCPUsDefault)
{
  const auto canopen_settings = lynx_system_->GetCANopenSettings();

  EXPECT_EQ(canopen_settings.canopen_thread_cpu, -1);
  EXPECT_EQ(canopen_settings.rpdo_dispatch_cpu, -1);
  EXPECT_EQ(lynx_system_->GetGPIOWatchdogCPU(), -1);
  EXPECT_EQ(lynx_system_->GetGPIOMonitorCPU(), -1);
}

TEST_F(TestLynxSystem, RTThreadCPUsCANPinnedOnlyWhenSet)
{
  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["canopen_thread_cpu"] = "0";
  hardware_info.hardware_parameters["rpdo_dispatch_cpu"] = "0";

  auto lynx_system = std::make_shared<LynxSystemWrapper>();
  ASSERT_EQ(
    lynx_system->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
    hardware_interface::CallbackReturn::SUCCESS);

  const auto canopen_settings = lynx_system->GetCANopenSettings();
  EXPECT_EQ(canopen_settings.canopen_thread_cpu, 0);
  EXPECT_EQ(canopen_settings.rpdo_dispatch_cpu, 0);

  hardware_info.hardware_parameters["canopen_thread_cpu"] = "-1";
  hardware_info.hardware_parameters["rpdo_dispatch_cpu"] = "-1";
  lynx_system = std::make_shared<LynxSystemWrapper>();
  ASSERT_EQ(
    lynx_system->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
    hardware_interface::CallbackReturn::SUCCESS);

  EXPECT_EQ(lynx_system->GetCANopenSettings().canopen_thread_cpu, -1);
  EXPECT_EQ(lynx_system->GetCANopenSettings().rpdo_dispatch_cpu, -1);
}

TEST_F(TestLynxSystem, RTThreadCPUsFromParameters)
{
  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["canopen_thread_cpu"] = "1";
  hardware_info.hardware_parameters["rpdo_dispatch_cpu"] = "-1";
  hardware_info.hardware_parameters["gpio_watchdog_cpu"] = "0";
  hardware_info.hardware_parameters["gpio_monitor_cpu"] = "-1";

  auto lynx_system = std::make_shared<LynxSystemWrapper>();
  ASSERT_EQ(
    lynx_system->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
    hardware_interface::CallbackReturn::SUCCESS);

  const auto canopen_settings = lynx_system->GetCANopenSettings();
  EXPECT_EQ(canopen_settings.canopen_thread_cpu, get_nprocs_conf() > 1 ? 1 : -1);
  EXPECT_EQ(canopen_settings.rpdo_dispatch_cpu, -1);
  EXPECT_EQ(lynx_system->GetGPIOWatchdogCPU(), 0);
  EXPECT_EQ(lynx_system->GetGPIOMonitorCPU(), -1);
}

TEST_F(TestLynxSystem, RTThreadCPUsInvalidAreNotPinned)
{
  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["canopen_thread_cpu"] = std::to_string(get_nprocs_conf());
  hardware_info.hardware_parameters["rpdo_dispatch_cpu"] = "-2";
  hardware_info.hardware_parameters["gpio_watchdog_cpu"] = "two";
  hardware_info.hardware_parameters["gpio_monitor_cpu"] = "";

  auto lynx_system = std::make_shared<LynxSystemWrapper>();
  ASSERT_EQ(
    lynx_system->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
    hardware_interface::CallbackReturn::SUCCESS);

  const auto canopen_settings = lynx_system->GetCANopenSettings();
  EXPECT_EQ(canopen_settings.canopen_thread_cpu, -1);
  EXPECT_EQ(canopen_settings.rpdo_dispatch_cpu, -1);
  EXPECT_EQ(lynx_system->GetGPIOWatchdogCPU(), -1);
  EXPECT_EQ(lynx_system->GetGPIOMonitorCPU(), -1);
}

TEST_F(TestLynxSystem, UpdateHwStates)
{
  const std::int32_t left_pos = 10;
  const std::int16_t left_vel = 20;
  const std::int16_t left_eff = 30;
  const std::int32_t right_pos = 40;
  const std::int16_t right_vel = 50;
  const std::int16_t right_eff = 60;

  const auto left_expected_pos = left_pos * husarion_ugv_hardware_interfaces_test::kRbtqPosFbToRad;
  const auto left_expected_vel = left_vel *
                                 husarion_ugv_hardware_interfaces_test::kRbtqVelFbToRadPerSec;
  const auto left_expected_eff =
    left_eff * husarion_ugv_hardware_interfaces_test::kRbtqCurrentFbToNewtonMeters;
  const auto right_expected_pos = right_pos *
                                  husarion_ugv_hardware_interfaces_test::kRbtqPosFbToRad;
  const auto right_expected_vel = right_vel *
                                  husarion_ugv_hardware_interfaces_test::kRbtqVelFbToRadPerSec;
  const auto right_expected_eff =
    right_eff * husarion_ugv_hardware_interfaces_test::kRbtqCurrentFbToNewtonMeters;

  husarion_ugv_hardware_interfaces::MotorDriverState left_motor_driver_state = {
    left_pos, left_vel, left_eff, {0, 0}, {0, 0}};
  husarion_ugv_hardware_interfaces::MotorDriverState right_motor_driver_state = {
    right_pos, right_vel, right_eff, {0, 0}, {0, 0}};

  husarion_ugv_hardware_interfaces::DriverData roboteq_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  // left - channel 2, right - channel 1
  roboteq_data.SetMotorsStates(right_motor_driver_state, left_motor_driver_state, false);

  EXPECT_CALL(
    *lynx_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::DEFAULT)))
    .WillOnce(::testing::ReturnRef(roboteq_data));

  ASSERT_NO_THROW(lynx_system_->UpdateHwStates());

  EXPECT_FLOAT_EQ(lynx_system_->GetHwStatesPositions()[0], left_expected_pos);
  EXPECT_FLOAT_EQ(lynx_system_->GetHwStatesPositions()[1], right_expected_pos);
  EXPECT_FLOAT_EQ(lynx_system_->GetHwStatesPositions()[2], left_expected_pos);
  EXPECT_FLOAT_EQ(lynx_system_->GetHwStatesPositions()[3], right_expected_pos);

  EXPECT_FLOAT_EQ(lynx_system_->GetHwStatesVelocities()[0], left_expected_vel);
  EXPECT_FLOAT_EQ(lynx_system_->GetHwStatesVelocities()[1], right_expected_vel);
  EXPECT_FLOAT_EQ(lynx_system_->GetHwStatesVelocities()[2], left_expected_vel);
  EXPECT_FLOAT_EQ(lynx_system_->GetHwStatesVelocities()[3], right_expected_vel);

  EXPECT_FLOAT_EQ(lynx_system_->GetHwStatesEfforts()[0], left_expected_eff);
  EXPECT_FLOAT_EQ(lynx_system_->GetHwStatesEfforts()[1], right_expected_eff);
  EXPECT_FLOAT_EQ(lynx_system_->GetHwStatesEfforts()[2], left_expected_eff);
  EXPECT_FLOAT_EQ(lynx_system_->GetHwStatesEfforts()[3], right_expected_eff);
}

TEST_F(TestLynxSystem, UpdateHwStatesDoesNotAllocate)
{
  using husarion_ugv_hardware_interfaces::DriverNames;
  using husarion_ugv_hardware_interfaces_test::CountAllocations;
  auto & robot_driver = *lynx_system_->mock_robot_driver;
  husarion_ugv_hardware_interfaces::DriverData driver_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  ON_CALL(robot_driver, GetData(::testing::_)).WillByDefault(::testing::ReturnRef(driver_data));

  const auto get_data = [&] { std::ignore = robot_driver.GetData(DriverNames::DEFAULT); };
  get_data();
  lynx_system_->UpdateHwStates();

  // A mocked call may allocate inside gmock, so only allocations beyond the GetData calls count.
  const auto get_data_allocations = CountAllocations(get_data);
  EXPECT_EQ(CountAllocations([&] { lynx_system_->UpdateHwStates(); }), get_data_allocations);
}

TEST_F(TestLynxSystem, UpdateMotorsStateDataTimedOut)
{
  husarion_ugv_hardware_interfaces::MotorDriverState motor_driver_state;

  husarion_ugv_hardware_interfaces::DriverData roboteq_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  roboteq_data.SetMotorsStates(motor_driver_state, motor_driver_state, true);

  EXPECT_CALL(
    *lynx_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::DEFAULT)))
    .WillOnce(::testing::ReturnRef(roboteq_data));

  lynx_system_->UpdateMotorsStateDataTimedOut();

  auto error_map = lynx_system_->GetRoboteqErrorFilter()->GetErrorMap();
  auto error = error_map.at(husarion_ugv_hardware_interfaces::error_filter_id_names.at(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::READ_PDO_MOTOR_STATES));

  EXPECT_TRUE(error);

  // check if reset error works
  roboteq_data.SetMotorsStates(motor_driver_state, motor_driver_state, false);

  EXPECT_CALL(
    *lynx_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::DEFAULT)))
    .WillOnce(::testing::ReturnRef(roboteq_data));

  lynx_system_->GetRoboteqErrorFilter()->SetClearErrorsFlag();
  lynx_system_->UpdateMotorsStateDataTimedOut();

  error_map = lynx_system_->GetRoboteqErrorFilter()->GetErrorMap();
  error = error_map.at(husarion_ugv_hardware_interfaces::error_filter_id_names.at(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::READ_PDO_MOTOR_STATES));

  EXPECT_FALSE(error);
}

TEST_F(TestLynxSystem, UpdateDriverStateMsg)
{
  // TODO requires subscribing to DriverState topic. Implement in the future or add abstraction for
  // system_ros_interface_
}

TEST_F(TestLynxSystem, UpdateFlagErrors)
{
  auto driver_state = husarion_ugv_hardware_interfaces::DriverState();
  driver_state.fault_flags = 0b01;

  husarion_ugv_hardware_interfaces::DriverData roboteq_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  roboteq_data.SetDriverState(driver_state, false);

  EXPECT_CALL(
    *lynx_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::DEFAULT)))
    .WillOnce(::testing::ReturnRef(roboteq_data));

  lynx_system_->UpdateFlagErrors();

  auto error_map = lynx_system_->GetRoboteqErrorFilter()->GetErrorMap();
  auto error = error_map.at(husarion_ugv_hardware_interfaces::error_filter_id_names.at(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::ROBOTEQ_DRIVER));

  EXPECT_TRUE(error);

  // check if reset error works
  driver_state.fault_flags = 0;
  roboteq_data.SetDriverState(driver_state, false);

  EXPECT_CALL(
    *lynx_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::DEFAULT)))
    .WillOnce(::testing::ReturnRef(roboteq_data));

  lynx_system_->GetRoboteqErrorFilter()->SetClearErrorsFlag();
  lynx_system_->UpdateFlagErrors();

  error_map = lynx_system_->GetRoboteqErrorFilter()->GetErrorMap();
  error = error_map.at(husarion_ugv_hardware_interfaces::error_filter_id_names.at(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::ROBOTEQ_DRIVER));

  EXPECT_FALSE(error);
}

TEST_F(TestLynxSystem, UpdateDriverStateDataTimedOut)
{
  husarion_ugv_hardware_interfaces::DriverState driver_state;

  husarion_ugv_hardware_interfaces::DriverData roboteq_data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  roboteq_data.SetDriverState(driver_state, true);

  EXPECT_CALL(
    *lynx_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::DEFAULT)))
    .WillOnce(::testing::ReturnRef(roboteq_data));

  lynx_system_->UpdateDriverStateDataTimedOut();

  auto error_map = lynx_system_->GetRoboteqErrorFilter()->GetErrorMap();
  auto error = error_map.at(husarion_ugv_hardware_interfaces::error_filter_id_names.at(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::READ_PDO_DRIVER_STATE));

  EXPECT_TRUE(error);

  // check if reset error works
  roboteq_data.SetDriverState(driver_state, false);

  EXPECT_CALL(
    *lynx_system_->mock_robot_driver,
    GetData(::testing::Eq(husarion_ugv_hardware_interfaces::DriverNames::DEFAULT)))
    .WillOnce(::testing::ReturnRef(roboteq_data));

  lynx_system_->GetRoboteqErrorFilter()->SetClearErrorsFlag();
  lynx_system_->UpdateDriverStateDataTimedOut();

  error_map = lynx_system_->GetRoboteqErrorFilter()->GetErrorMap();
  error = error_map.at(husarion_ugv_hardware_interfaces::error_filter_id_names.at(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::READ_PDO_DRIVER_STATE));

  EXPECT_FALSE(error);
}

TEST_F(TestLynxSystem, GetSpeedCommands)
{
  const auto fl_v = 0.1;
  const auto fr_v = 0.2;
  const auto rl_v = 0.3;
  const auto rr_v = 0.4;

  std::vector<double> velocities = {fl_v, fr_v, rl_v, rr_v};
  lynx_system_->SetHwCommandsVelocities(velocities);
  const auto speed_cmd = lynx_system_->GetSpeedCommands();

  // only front left and front right motors are used for speed commands
  ASSERT_EQ(speed_cmd.size(), 2);
  EXPECT_FLOAT_EQ(speed_cmd[0], fl_v);
  EXPECT_FLOAT_EQ(speed_cmd[1], fr_v);
}

TEST_F(TestLynxSystem, DiagnoseStatus)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  // left - channel 2, right - channel 1
  data.SetMotorsStates({0, 0, 25, {0, 0}, {0, 0}}, {0, 0, -40, {0, 0}, {0, 0}}, false);
  data.SetDriverState(MakeDriverState(40), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseStatus(status);

  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("Lynx system status monitoring.", status.message);
  EXPECT_FLOAT_EQ(1.5, std::stof(GetDiagnosticValue(status, "Driver battery current (A)")));
  EXPECT_FLOAT_EQ(40.0, std::stof(GetDiagnosticValue(status, "Driver voltage (V)")));
  EXPECT_FLOAT_EQ(2.5, std::stof(GetDiagnosticValue(status, "Motor current right (A)")));
  EXPECT_FLOAT_EQ(-4.0, std::stof(GetDiagnosticValue(status, "Motor current left (A)")));

  // The shipped Roboteq profile stops the motors at 85 C.
  data.SetDriverState(MakeDriverState(75), false);
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseStatus(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
}

TEST_F(TestLynxSystem, DiagnoseErrorsSingleLatePDOIsAWarning)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  husarion_ugv_hardware_interfaces::MotorDriverState motor_state{};
  data.SetMotorsStates(motor_state, motor_state, true);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("True", GetDiagnosticValue(status, "Driver warning: motor_states_data_timed_out"));
  EXPECT_EQ("1", GetDiagnosticValue(status, "PDO timeouts since the last report"));

  // The count is per report, and fresh data clears the warning.
  data.SetMotorsStates(motor_state, motor_state, false);
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "PDO timeouts since the last report"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsDriverFaultIsAnError)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  // fault flag bit 0 - overheat
  data.SetDriverState(MakeDriverState(40, 0b00000001), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("True", GetDiagnosticValue(status, "Driver error: fault_flag.overheat"));

  lynx_system_->GetRoboteqErrorFilter()->UpdateError(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::ROBOTEQ_DRIVER, true);
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ("True", GetDiagnosticValue(status, "Motor controller fault"));
  EXPECT_EQ(
    "a successful E-stop reset, a torque disable, or a torque enable once the motor controllers "
    "confirm it",
    GetDiagnosticValue(status, "Latched errors clear on"));

  // Clear the overheat latch, so only the CAN error can make this an error.
  lynx_system_->GetRoboteqErrorFilter()->SetClearErrorsFlag();
  lynx_system_->GetRoboteqErrorFilter()->UpdateError(
    husarion_ugv_hardware_interfaces::ErrorsFilterIds::ROBOTEQ_DRIVER, false);
  ASSERT_FALSE(lynx_system_->GetRoboteqErrorFilter()->IsError());
  data.SetDriverState(MakeDriverState(40), false);
  data.SetCANError(true);
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("True", GetDiagnosticValue(status, "Driver error: can_error"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsCurrentLimitIsAWarning)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  // runtime flag bit 0 - amps_limit_active, channel 1 is the right motor
  data.SetDriverState(MakeDriverState(40, 0, 0b00000001), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("current limit active", GetDiagnosticValue(status, "Driver warning: right motor"));

  // With a real fault next to it the current limit is still not listed as an error.
  data.SetDriverState(MakeDriverState(40, 0b00000001, 0b00000001), false);
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ(
    "<missing>",
    GetDiagnosticValue(status, "Driver error: channel_1_motor.runtime_error.amps_limit_active"));
  EXPECT_EQ("current limit active", GetDiagnosticValue(status, "Driver warning: right motor"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsSafetyStopHeldByTheEStopIsOK)
{
  using husarion_ugv_hardware_interfaces::EStopLatchSource;
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kSafetyStopActive = 0b00001000;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40, 0, kSafetyStopActive), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));

  // A parked robot: the latched e-stop holds the motors through the safety stop.
  lynx_system_->e_stop_diagnostics->SetSource(EStopLatchSource::STARTUP);
  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("safety stop (held by the e-stop)", GetDiagnosticValue(status, "Driver: right motor"));
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Driver warning: right motor"));

  // A current limit next to it is still a warning.
  data.SetDriverState(MakeDriverState(40, 0, kSafetyStopActive | 0b00000001), false);
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("current limit active", GetDiagnosticValue(status, "Driver warning: right motor"));

  // With the e-stop released nothing should hold the motors.
  data.SetDriverState(MakeDriverState(40, 0, kSafetyStopActive), false);
  lynx_system_->e_stop_diagnostics->SetSource(EStopLatchSource::RELEASED);
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("safety stop active", GetDiagnosticValue(status, "Driver warning: right motor"));
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Driver: right motor"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsTorqueDisableWithTheEmergencyStopBitIsAWarning)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;
  // The unnamed runtime bit the controller sets with its emergency stop.
  constexpr std::uint8_t kEmergencyStopRuntimeBit = 0b10000000;

  auto state = MakeDriverState(40, kEmergencyStopFault, kEmergencyStopRuntimeBit);
  state.runtime_stat_flag_channel_2 = kEmergencyStopRuntimeBit;
  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(state, false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  ON_CALL(*lynx_system_->mock_e_stop, ReadEStopState()).WillByDefault(::testing::Return(true));

  // Without a torque disable request the bit is a fault and is named in the task.
  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ(
    "True", GetDiagnosticValue(status, "Driver error: channel_1_motor.runtime_error.bit_7"));

  lynx_system_->MotorTorqueEnable(false);
  lynx_system_->UpdateFlagErrors();

  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("Motor torque disabled on request.", status.message);
  EXPECT_EQ(
    "True", GetDiagnosticValue(status, "Driver warning: channel_1_motor.runtime_error.bit_7"));
  EXPECT_EQ(
    "True", GetDiagnosticValue(status, "Driver warning: channel_2_motor.runtime_error.bit_7"));
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));

  // Any other unnamed bit is still a fault while the torque is off.
  state.script_flags = 0b00100000;
  data.SetDriverState(state, false);
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("True", GetDiagnosticValue(status, "Driver error: script_flag.bit_5"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsTorqueRequestEndsWhenNotConfirmed)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  ON_CALL(*lynx_system_->mock_e_stop, ReadEStopState()).WillByDefault(::testing::Return(true));

  // A disable that never reaches the controller: its flags never show the emergency stop.
  EXPECT_CALL(*lynx_system_->mock_robot_driver, TurnOnEStop())
    .WillOnce(::testing::Throw(std::runtime_error("SDO write not sent")));
  EXPECT_THROW(lynx_system_->MotorTorqueEnable(false), std::runtime_error);
  lynx_system_->UpdateFlagErrors();
  lynx_system_->AgeTorqueRequest();
  lynx_system_->UpdateFlagErrors();

  // A later emergency stop fault is not covered by that old request.
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  lynx_system_->UpdateFlagErrors();
  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Driver warning: motor torque"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsTorqueConfirmationAfterTheDeadlineIsNotOne)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  ON_CALL(*lynx_system_->mock_e_stop, ReadEStopState()).WillByDefault(::testing::Return(true));

  lynx_system_->MotorTorqueEnable(false);
  lynx_system_->AgeTorqueRequest();
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  lynx_system_->UpdateFlagErrors();

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Driver warning: motor torque"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsResetKeepsARequestMadeDuringIt)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  lynx_system_->set_lifecycle_state(
    rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "test_active"));

  // Another service thread latches the controllers again after the reset released the line.
  EXPECT_CALL(*lynx_system_->mock_e_stop, ResetEStop()).WillOnce(::testing::Invoke([this]() {
    lynx_system_->MarkRelatchAfterRefusedReset();
  }));
  lynx_system_->ResetEStop();
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  lynx_system_->UpdateFlagErrors();

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ(
    "disabled after a refused E-stop reset",
    GetDiagnosticValue(status, "Driver warning: motor torque"));
}

TEST_F(TestLynxSystem, ResetEStopRefusalWhenInactiveIsRecorded)
{
  EXPECT_THROW(lynx_system_->ResetEStop(), std::runtime_error);
  EXPECT_THAT(
    lynx_system_->e_stop_diagnostics->Get().last_refused_reset,
    ::testing::HasSubstr("not in ACTIVE state"));
}

class TestLynxSystemChargerReset : public TestLynxSystem
{
public:
  // A new system, so the parameter is read by on_init like on the robot.
  void Init(
    const std::string & allow_driving_on_wired_charger, const bool charger_at_start = false,
    const std::string & parameter = "allow_driving_on_wired_charger")
  {
    lynx_system_ = std::make_shared<LynxSystemWrapper>();
    lynx_system_->SetChargerConnected(charger_at_start);
    auto hardware_info = hardware_info_;
    if (!allow_driving_on_wired_charger.empty()) {
      hardware_info.hardware_parameters[parameter] = allow_driving_on_wired_charger;
    }
    ASSERT_EQ(
      lynx_system_->on_init(
        husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
      hardware_interface::CallbackReturn::SUCCESS);
    ASSERT_EQ(
      lynx_system_->on_configure(rclcpp_lifecycle::State()),
      hardware_interface::CallbackReturn::SUCCESS);
    lynx_system_->set_lifecycle_state(
      rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "test_active"));
  }

  std::string LastRefusedReset() const
  {
    return lynx_system_->e_stop_diagnostics->Get().last_refused_reset;
  }
};

TEST_F(TestLynxSystemChargerReset, RefusedOnChargerByDefault)
{
  for (const auto & value : {"", "false", "False"}) {
    Init(value);
    lynx_system_->SetChargerConnected(true);
    EXPECT_CALL(*lynx_system_->mock_e_stop, ResetEStop()).Times(0);
    EXPECT_THROW(lynx_system_->ResetEStop(), std::runtime_error) << value;
    EXPECT_THAT(LastRefusedReset(), ::testing::HasSubstr("connected to a charger")) << value;
    ::testing::Mock::VerifyAndClearExpectations(lynx_system_->mock_e_stop.get());
  }
}

TEST_F(TestLynxSystemChargerReset, InvalidParameterFailsTheStart)
{
  for (const auto & parameter : {"allow_driving_on_wired_charger", "e_stop_reset_while_charging"}) {
    for (const auto & value : {"0", "no", "maybe"}) {
      auto lynx_system = std::make_shared<LynxSystemWrapper>();
      auto hardware_info = hardware_info_;
      hardware_info.hardware_parameters[parameter] = value;
      EXPECT_NE(
        lynx_system->on_init(
          husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
        hardware_interface::CallbackReturn::SUCCESS)
        << parameter << "=" << value;
    }
  }
}

TEST_F(TestLynxSystemChargerReset, AllowedWithoutCharger)
{
  Init("");
  lynx_system_->SetChargerConnected(false);
  EXPECT_CALL(*lynx_system_->mock_e_stop, ResetEStop()).Times(1);
  EXPECT_NO_THROW(lynx_system_->ResetEStop());
  EXPECT_EQ("", LastRefusedReset());
}

TEST_F(TestLynxSystemChargerReset, AllowedOnChargerByParameter)
{
  for (const auto & value : {"true", "True"}) {
    Init(value);
    lynx_system_->SetChargerConnected(true);
    EXPECT_CALL(*lynx_system_->mock_e_stop, ResetEStop()).Times(1);
    EXPECT_NO_THROW(lynx_system_->ResetEStop()) << value;
    ::testing::Mock::VerifyAndClearExpectations(lynx_system_->mock_e_stop.get());
  }
}

TEST_F(TestLynxSystemChargerReset, AllowedByParameterDoesNotReadTheCharger)
{
  Init("true");
  EXPECT_CALL(*lynx_system_->mock_gpio_controller, QueryControlInterfaceIOStates()).Times(0);
  EXPECT_CALL(*lynx_system_->mock_e_stop, ResetEStop()).Times(1);
  EXPECT_NO_THROW(lynx_system_->ResetEStop());
}

TEST_F(TestLynxSystemChargerReset, RefusedWhenTheChargerStateCannotBeRead)
{
  Init("");
  ON_CALL(*lynx_system_->mock_gpio_controller, QueryControlInterfaceIOStates())
    .WillByDefault(::testing::Throw(std::runtime_error("GPIO monitor thread is not running!")));
  EXPECT_CALL(*lynx_system_->mock_e_stop, ResetEStop()).Times(0);
  EXPECT_THROW(lynx_system_->ResetEStop(), std::runtime_error);
  EXPECT_THAT(LastRefusedReset(), ::testing::HasSubstr("charger state could not be read"));

  // A state without the charger pin is as unknown as a failed read.
  ON_CALL(*lynx_system_->mock_gpio_controller, QueryControlInterfaceIOStates())
    .WillByDefault(
      ::testing::Return(std::unordered_map<husarion_ugv_hardware_interfaces::GPIOPin, bool>{}));
  EXPECT_THROW(lynx_system_->ResetEStop(), std::runtime_error);
  EXPECT_THAT(LastRefusedReset(), ::testing::HasSubstr("charger state could not be read"));
}

TEST_F(TestLynxSystemChargerReset, InactiveRefusalComesFirst)
{
  Init("");
  lynx_system_->SetChargerConnected(true);
  lynx_system_->set_lifecycle_state(
    rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "test_inactive"));
  EXPECT_THROW(lynx_system_->ResetEStop(), std::runtime_error);
  EXPECT_THAT(LastRefusedReset(), ::testing::HasSubstr("not in ACTIVE state"));
}

TEST_F(TestLynxSystemChargerReset, ChargerUnpluggedAfterARefusalAllowsTheReset)
{
  Init("");
  lynx_system_->SetChargerConnected(true);
  EXPECT_THROW(lynx_system_->ResetEStop(), std::runtime_error);
  lynx_system_->SetChargerConnected(false);
  EXPECT_CALL(*lynx_system_->mock_e_stop, ResetEStop()).Times(1);
  EXPECT_NO_THROW(lynx_system_->ResetEStop());
}

// Longer than ChargerConnectEdge::kDefaultDebounceNs.
constexpr auto kChargerDebounceWait = std::chrono::milliseconds(300);

TEST_F(TestLynxSystemChargerReset, ChargerPlugInTriggersTheEStop)
{
  Init("");
  ASSERT_TRUE(lynx_system_->gpio_event_callback);
  std::this_thread::sleep_for(kChargerDebounceWait);
  EXPECT_CALL(*lynx_system_->mock_e_stop, TriggerEStopFromCharger()).Times(0);
  lynx_system_->UpdateEStopState();

  lynx_system_->ChargerEdge(true);
  lynx_system_->UpdateEStopState();
  ::testing::Mock::VerifyAndClearExpectations(lynx_system_->mock_e_stop.get());

  std::this_thread::sleep_for(kChargerDebounceWait);
  EXPECT_CALL(*lynx_system_->mock_e_stop, TriggerEStopFromCharger())
    .WillOnce(::testing::Return(true));
  lynx_system_->UpdateEStopState();
  lynx_system_->UpdateEStopState();
  ::testing::Mock::VerifyAndClearExpectations(lynx_system_->mock_e_stop.get());

  // Unplugged and plugged in again: a new trigger.
  lynx_system_->ChargerEdge(false);
  std::this_thread::sleep_for(kChargerDebounceWait);
  lynx_system_->UpdateEStopState();
  lynx_system_->ChargerEdge(true);
  std::this_thread::sleep_for(kChargerDebounceWait);
  EXPECT_CALL(*lynx_system_->mock_e_stop, TriggerEStopFromCharger())
    .WillOnce(::testing::Return(true));
  lynx_system_->UpdateEStopState();
}

// That the failed request stays pending and is retried is tested on EStop
// (ChargerTriggerWhoseGPIOWriteThrowsIsRetriedByTheRead).
TEST_F(TestLynxSystemChargerReset, ChargerPlugInIsRequestedOnceWhenItsGPIOWriteFails)
{
  Init("");
  std::this_thread::sleep_for(kChargerDebounceWait);
  lynx_system_->UpdateEStopState();
  lynx_system_->ChargerEdge(true);
  std::this_thread::sleep_for(kChargerDebounceWait);
  // The e-stop keeps a failed request pending and retries it on its reads: called only once.
  EXPECT_CALL(*lynx_system_->mock_e_stop, TriggerEStopFromCharger())
    .WillOnce(::testing::Throw(std::runtime_error("GPIO write failed")));
  EXPECT_NO_THROW(lynx_system_->UpdateEStopState());
  EXPECT_NO_THROW(lynx_system_->UpdateEStopState());
}

TEST_F(TestLynxSystemChargerReset, ChargerConnectedAtStartIsNotAPlugIn)
{
  Init("", true);
  EXPECT_CALL(*lynx_system_->mock_e_stop, TriggerEStopFromCharger()).Times(0);
  std::this_thread::sleep_for(kChargerDebounceWait);
  lynx_system_->UpdateEStopState();
  std::this_thread::sleep_for(kChargerDebounceWait);
  lynx_system_->UpdateEStopState();
}

TEST_F(TestLynxSystemChargerReset, ChargerPlugInIgnoredWhenDrivingOnTheChargerIsAllowed)
{
  Init("true");
  EXPECT_CALL(*lynx_system_->mock_e_stop, TriggerEStopFromCharger()).Times(0);
  std::this_thread::sleep_for(kChargerDebounceWait);
  lynx_system_->UpdateEStopState();
  lynx_system_->ChargerEdge(true);
  std::this_thread::sleep_for(kChargerDebounceWait);
  lynx_system_->UpdateEStopState();
}

TEST_F(TestLynxSystemChargerReset, DeprecatedParameterStillAllowsDrivingOnTheCharger)
{
  Init("true", false, "e_stop_reset_while_charging");
  EXPECT_CALL(*lynx_system_->mock_e_stop, TriggerEStopFromCharger()).Times(0);
  std::this_thread::sleep_for(kChargerDebounceWait);
  lynx_system_->UpdateEStopState();
  lynx_system_->ChargerEdge(true);
  std::this_thread::sleep_for(kChargerDebounceWait);
  lynx_system_->UpdateEStopState();

  EXPECT_CALL(*lynx_system_->mock_e_stop, ResetEStop()).Times(1);
  EXPECT_NO_THROW(lynx_system_->ResetEStop());
}

TEST_F(TestLynxSystemChargerReset, ChargerPluggedInDuringAResetLatchesAfterTheDebounce)
{
  // Plugged in after the reset read CHRG_SENSE: the reset completes, the plug-in latches the
  // e-stop once the debounce has passed.
  Init("");
  std::this_thread::sleep_for(kChargerDebounceWait);
  lynx_system_->UpdateEStopState();

  EXPECT_CALL(*lynx_system_->mock_e_stop, ResetEStop()).WillOnce(::testing::Invoke([this]() {
    lynx_system_->ChargerEdge(true);
  }));
  EXPECT_CALL(*lynx_system_->mock_e_stop, TriggerEStopFromCharger()).Times(0);
  EXPECT_NO_THROW(lynx_system_->ResetEStop());
  lynx_system_->UpdateEStopState();
  ::testing::Mock::VerifyAndClearExpectations(lynx_system_->mock_e_stop.get());

  std::this_thread::sleep_for(kChargerDebounceWait);
  EXPECT_CALL(*lynx_system_->mock_e_stop, TriggerEStopFromCharger())
    .WillOnce(::testing::Return(true));
  lynx_system_->UpdateEStopState();
  lynx_system_->UpdateEStopState();
}

TEST_F(TestLynxSystemChargerReset, ChargerPlugInShorterThanTheDebounceIsIgnored)
{
  Init("");
  EXPECT_CALL(*lynx_system_->mock_e_stop, TriggerEStopFromCharger()).Times(0);
  std::this_thread::sleep_for(kChargerDebounceWait);
  lynx_system_->UpdateEStopState();
  lynx_system_->ChargerEdge(true);
  lynx_system_->UpdateEStopState();
  lynx_system_->ChargerEdge(false);
  std::this_thread::sleep_for(kChargerDebounceWait);
  lynx_system_->UpdateEStopState();
}

TEST_F(TestLynxSystemChargerReset, ChargerEStopDiagnostics)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;

  Init("");
  lynx_system_->e_stop_diagnostics->SetSource(
    husarion_ugv_hardware_interfaces::EStopLatchSource::CHARGER);
  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseEStop(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_THAT(status.message, ::testing::HasSubstr("wired charger"));
  EXPECT_EQ("wired charger (CHRG_SENSE)", GetDiagnosticValue(status, "Source"));
  EXPECT_EQ("enabled", GetDiagnosticValue(status, "Charger e-stop"));

  Init("true");
  diagnostic_updater::DiagnosticStatusWrapper allowed;
  lynx_system_->DiagnoseEStop(allowed);
  EXPECT_EQ(
    "disabled (allow_driving_on_wired_charger)", GetDiagnosticValue(allowed, "Charger e-stop"));
}

TEST_F(TestLynxSystem, DriversDiagnosticDataUpdateDoesNotWaitForTheDiagnostics)
{
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  lynx_system_->UpdateDriversDiagnosticData();
  constexpr std::uint8_t kOverheat = 0b00000001;
  data.SetDriverState(MakeDriverState(50, kOverheat), false);

  std::promise<void> locked;
  std::promise<void> release;
  std::thread diagnostics([&]() {
    std::lock_guard<std::mutex> lck(lynx_system_->DriversDiagnosticDataMutex());
    locked.set_value();
    release.get_future().wait();
  });
  locked.get_future().wait();
  lynx_system_->UpdateDriversDiagnosticData();
  release.set_value();
  diagnostics.join();

  auto snapshot = lynx_system_->GetDriversDiagnosticData();
  ASSERT_EQ(1u, snapshot.size());
  EXPECT_FLOAT_EQ(40.0, snapshot[0].data.GetDriverState().GetHeatsinkTemperature());

  lynx_system_->UpdateDriversDiagnosticData();
  snapshot = lynx_system_->GetDriversDiagnosticData();
  EXPECT_FLOAT_EQ(50.0, snapshot[0].data.GetDriverState().GetHeatsinkTemperature());
  EXPECT_TRUE(snapshot[0].data.GetFaultFlag().IsError());
}

TEST(TorqueRequestState, ReplaceKeepsANewerRequest)
{
  using husarion_ugv_hardware_interfaces::TorqueRequest;
  husarion_ugv_hardware_interfaces::TorqueRequestState state;

  state.Set(TorqueRequest::DISABLE_PENDING);
  const auto old_request = state.Load();
  state.Set(TorqueRequest::DISABLE_PENDING);
  EXPECT_FALSE(state.Replace(old_request, TorqueRequest::NONE));
  EXPECT_EQ(TorqueRequest::DISABLE_PENDING, state.Get());

  state.ClearGeneration(old_request.generation);
  EXPECT_EQ(TorqueRequest::DISABLE_PENDING, state.Get());

  const auto current = state.Load();
  EXPECT_TRUE(state.Replace(current, TorqueRequest::DISABLED));
  state.ClearGeneration(current.generation);
  EXPECT_EQ(TorqueRequest::NONE, state.Get());
}

TEST_F(TestLynxSystem, DiagnoseErrorsTorqueRequestAfterRefusedReset)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  lynx_system_->set_lifecycle_state(
    rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "test_active"));

  // A refused reset of a latched E-stop latches the controller's emergency stop again, which is
  // not a fault, and not a torque disable anybody asked for either.
  EXPECT_CALL(*lynx_system_->mock_e_stop, ResetEStop()).WillOnce(::testing::Invoke([this]() {
    // The real EStop calls this hook before it latches the controllers again.
    lynx_system_->MarkRelatchAfterRefusedReset();
    throw std::runtime_error("E-stop reset refused: triggered during the reset.");
  }));
  EXPECT_THROW(lynx_system_->ResetEStop(), std::runtime_error);
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  lynx_system_->UpdateFlagErrors();

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("Motor controllers latched again after a refused E-stop reset.", status.message);
  EXPECT_EQ(
    "disabled after a refused E-stop reset",
    GetDiagnosticValue(status, "Driver warning: motor torque"));

  // When the torque comes back without an enable, the request is over and the next emergency
  // stop fault is an error.
  data.SetDriverState(MakeDriverState(40), false);
  lynx_system_->UpdateFlagErrors();
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  lynx_system_->UpdateFlagErrors();
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
}

TEST_F(TestLynxSystem, DiagnoseErrorsRelatchFlagsBeforeTheResetReturns)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  lynx_system_->set_lifecycle_state(
    rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "test_active"));

  // The control loop sees the fault of the latch while the reset is still returning.
  EXPECT_CALL(*lynx_system_->mock_e_stop, ResetEStop()).WillOnce(::testing::Invoke([&]() {
    lynx_system_->MarkRelatchAfterRefusedReset();
    data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
    lynx_system_->UpdateFlagErrors();
    throw std::runtime_error("E-stop reset refused: triggered during the reset.");
  }));
  EXPECT_THROW(lynx_system_->ResetEStop(), std::runtime_error);

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsRefusedResetThatDidNotLatchHidesNothing)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  lynx_system_->set_lifecycle_state(
    rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "test_active"));

  // A reset refused while driving does not touch the controllers, so a following emergency stop
  // fault is a real one.
  EXPECT_CALL(*lynx_system_->mock_e_stop, ResetEStop()).WillOnce(::testing::Invoke([this]() {
    throw std::runtime_error("Cannot reset the E-stop: the last velocity commands are not zero.");
  }));
  EXPECT_THROW(lynx_system_->ResetEStop(), std::runtime_error);
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  lynx_system_->UpdateFlagErrors();

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Driver warning: motor torque"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsTorqueBackWithoutEnableClearsTheDisable)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  ON_CALL(*lynx_system_->mock_e_stop, ReadEStopState()).WillByDefault(::testing::Return(true));

  lynx_system_->MotorTorqueEnable(false);
  lynx_system_->UpdateFlagErrors();

  // The torque comes back without an enable, for example after a successful reset. The motor
  // controller fault the disable latched must not stay an ERROR.
  data.SetDriverState(MakeDriverState(40), false);
  lynx_system_->UpdateFlagErrors();
  lynx_system_->UpdateFlagErrors();

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsTorqueDisableNextToAnotherLatchedErrorNamesOnlyThatError)
{
  using husarion_ugv_hardware_interfaces::ErrorsFilterIds;
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  ON_CALL(*lynx_system_->mock_e_stop, ReadEStopState()).WillByDefault(::testing::Return(true));

  lynx_system_->MotorTorqueEnable(false);
  lynx_system_->UpdateFlagErrors();
  lynx_system_->UpdateFlagErrors();
  lynx_system_->GetRoboteqErrorFilter()->UpdateError(ErrorsFilterIds::READ_PDO_MOTOR_STATES, true);

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("Motor state data timing out.", status.message);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));

  // The torque comes back without an enable: the disable's latch ends, the other one stays.
  data.SetDriverState(MakeDriverState(40), false);
  lynx_system_->UpdateFlagErrors();
  lynx_system_->UpdateFlagErrors();
  EXPECT_FALSE(lynx_system_->GetRoboteqErrorFilter()->IsError(ErrorsFilterIds::ROBOTEQ_DRIVER));
  EXPECT_TRUE(
    lynx_system_->GetRoboteqErrorFilter()->IsError(ErrorsFilterIds::READ_PDO_MOTOR_STATES));

  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ("Motor state data timing out.", status.message);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsFaultLatchedDuringTorqueDisableIsAnError)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;
  constexpr std::uint8_t kOverheat = 0b00000001;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  ON_CALL(*lynx_system_->mock_e_stop, ReadEStopState()).WillByDefault(::testing::Return(true));

  lynx_system_->MotorTorqueEnable(false);
  lynx_system_->UpdateFlagErrors();

  // An overheat while the torque is off latches the controller fault. The flag reset clears the
  // live flag, but the latched fault must not hide behind the torque disable.
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault | kOverheat), false);
  lynx_system_->UpdateFlagErrors();
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  lynx_system_->UpdateFlagErrors();

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("True", GetDiagnosticValue(status, "Motor controller fault"));
  EXPECT_EQ("disabled on request", GetDiagnosticValue(status, "Driver warning: motor torque"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsTorqueDisableWithATimedOutWriteIsAWarning)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  ON_CALL(*lynx_system_->mock_e_stop, ReadEStopState()).WillByDefault(::testing::Return(true));

  // An SDO write that times out may still have reached the Roboteq and cut the torque.
  EXPECT_CALL(*lynx_system_->mock_robot_driver, TurnOnEStop())
    .WillOnce(::testing::Throw(std::runtime_error("SDO write timed out")));
  EXPECT_THROW(lynx_system_->MotorTorqueEnable(false), std::runtime_error);
  lynx_system_->UpdateFlagErrors();

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("Motor torque disabled on request.", status.message);
}

TEST_F(TestLynxSystem, DiagnoseErrorsTorqueDisabledByRequestIsAWarning)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  ON_CALL(*lynx_system_->mock_e_stop, ReadEStopState()).WillByDefault(::testing::Return(true));

  // Without a torque disable request the same fault is an error.
  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);

  lynx_system_->MotorTorqueEnable(false);
  lynx_system_->UpdateFlagErrors();

  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("disabled on request", GetDiagnosticValue(status, "Driver warning: motor torque"));

  // The latched motor controller fault comes from the same flag, so it is not an error.
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));

  // Any other fault next to it is still an error, listed without the torque disable.
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault | 0b00000001), false);
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("True", GetDiagnosticValue(status, "Driver error: fault_flag.overheat"));
  EXPECT_EQ(
    "<missing>",
    GetDiagnosticValue(status, "Driver error: fault_flag.emergency_stop (torque disabled)"));
  EXPECT_EQ("disabled on request", GetDiagnosticValue(status, "Driver warning: motor torque"));

  // The torque enable lasts until the driver stops reporting the emergency stop. Its fault flags
  // arrive later than the enable, so the first sample after it is still the old one.
  lynx_system_->MotorTorqueEnable(true);
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  lynx_system_->UpdateFlagErrors();
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));

  data.SetDriverState(MakeDriverState(40), false);
  lynx_system_->UpdateFlagErrors();
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));

  // After that the same fault is an error again.
  data.SetDriverState(MakeDriverState(40, kEmergencyStopFault), false);
  lynx_system_->UpdateFlagErrors();
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("True", GetDiagnosticValue(status, "Motor controller fault"));
}

TEST_F(TestLynxSystem, DiagnoseErrorsTorqueToggleWithTheEStopLatchedEndsOK)
{
  using husarion_ugv_hardware_interfaces::EStopLatchSource;
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;
  using husarion_ugv_hardware_interfaces_test::MakeDriverState;
  constexpr std::uint8_t kEmergencyStopFault = 0b00010000;
  constexpr std::uint8_t kSafetyStopActive = 0b00001000;
  // A runtime flag bit without a name, which the Roboteq raises with the emergency stop.
  constexpr std::uint8_t kUnnamedRuntimeFlag = 0b10000000;

  const auto parked_state = [&](const bool emergency_stop) {
    auto state = MakeDriverState(
      40, emergency_stop ? kEmergencyStopFault : 0,
      kSafetyStopActive | (emergency_stop ? kUnnamedRuntimeFlag : 0));
    state.runtime_stat_flag_channel_2 = state.runtime_stat_flag_channel_1;
    return state;
  };

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  data.SetDriverState(parked_state(false), false);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));
  ON_CALL(*lynx_system_->mock_e_stop, ReadEStopState()).WillByDefault(::testing::Return(true));
  lynx_system_->e_stop_diagnostics->SetSource(EStopLatchSource::STARTUP);

  const auto diagnose = [this]() {
    diagnostic_updater::DiagnosticStatusWrapper status;
    lynx_system_->UpdateFlagErrors();
    lynx_system_->DiagnoseErrors(status);
    return diagnostic_msgs::msg::DiagnosticStatus(status);
  };

  lynx_system_->MotorTorqueEnable(false);
  data.SetDriverState(parked_state(true), false);
  auto status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("Motor torque disabled on request.", status.message);

  lynx_system_->MotorTorqueEnable(true);
  status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));

  data.SetDriverState(parked_state(false), false);
  status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("safety stop (held by the e-stop)", GetDiagnosticValue(status, "Driver: right motor"));
  EXPECT_EQ("safety stop (held by the e-stop)", GetDiagnosticValue(status, "Driver: left motor"));
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Motor controller fault"));
}

TEST_F(TestLynxSystem, DiagnoseStatusCountsPDOTimeouts)
{
  using husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;

  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::ReturnRef(data));

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseStatus(status);
  EXPECT_EQ("0", GetDiagnosticValue(status, "PDO timeouts in the last hour"));

  // Two separate timeouts, the second lasting three cycles.
  husarion_ugv_hardware_interfaces::MotorDriverState motor_state{};
  for (const bool timed_out : {true, false, true, true, true}) {
    data.SetMotorsStates(motor_state, motor_state, timed_out);
  }

  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseStatus(status);
  EXPECT_EQ("2", GetDiagnosticValue(status, "PDO timeouts in the last hour"));

  // The hour keeps them across reports.
  status.clearSummary();
  status.values.clear();
  lynx_system_->DiagnoseStatus(status);
  EXPECT_EQ("2", GetDiagnosticValue(status, "PDO timeouts in the last hour"));
}

TEST_F(TestLynxSystem, DiagnoseStatusStaleWhenDataUnavailable)
{
  ON_CALL(*lynx_system_->mock_robot_driver, GetData(::testing::_))
    .WillByDefault(::testing::Throw(std::runtime_error("no data")));

  diagnostic_updater::DiagnosticStatusWrapper status;
  lynx_system_->DiagnoseStatus(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::STALE, status.level);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  const auto result = RUN_ALL_TESTS();
  return result;
}
