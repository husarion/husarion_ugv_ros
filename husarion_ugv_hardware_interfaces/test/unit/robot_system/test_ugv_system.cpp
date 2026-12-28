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

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "husarion_ugv_msgs/msg/battery_protection.hpp"

#include "husarion_ugv_hardware_interfaces/robot_system/ugv_system.hpp"

#include "utils/allocation_counter.hpp"
#include "utils/system_test_utils.hpp"

namespace
{

template <typename InterfacePtr>
std::map<std::string, double> InterfaceValues(const std::vector<InterfacePtr> & interfaces)
{
  std::map<std::string, double> values;
  for (const auto & interface : interfaces) {
    values[interface->get_name()] = interface->template get_optional<double>().value();
  }
  return values;
}

}  // namespace

class MockUGVSystem : public husarion_ugv_hardware_interfaces::UGVSystem
{
public:
  MockUGVSystem(const std::vector<std::string> & joint_order)
  : husarion_ugv_hardware_interfaces::UGVSystem(joint_order)
  {
    mock_robot_driver_ =
      std::make_shared<husarion_ugv_hardware_interfaces_test::MockRobotDriver::NiceMock>();
    mock_gpio_controller_ =
      std::make_shared<husarion_ugv_hardware_interfaces_test::MockGPIOController::NiceMock>();
    mock_e_stop_ = std::make_shared<husarion_ugv_hardware_interfaces_test::MockEStop::NiceMock>();

    ON_CALL(*this, DefineRobotDriver()).WillByDefault(::testing::Invoke([&]() {
      robot_driver_ = mock_robot_driver_;
    }));
    ON_CALL(*this, ConfigureGPIOController()).WillByDefault(::testing::Invoke([&]() {
      gpio_controller_ = mock_gpio_controller_;
    }));
    ON_CALL(*this, ConfigureEStop()).WillByDefault(::testing::Invoke([&]() {
      e_stop_ = mock_e_stop_;
    }));
  }

  MOCK_METHOD(void, ReadCANopenSettingsDriverCANIDs, (), (override));
  MOCK_METHOD(void, ConfigureGPIOController, (), (override));
  MOCK_METHOD(void, ConfigureEStop, (), (override));

  MOCK_METHOD(void, DefineRobotDriver, (), (override));

  MOCK_METHOD(void, UpdateHwStates, (), (override));
  MOCK_METHOD(bool, UpdateMotorsStateDataTimedOut, (), (override));
  MOCK_METHOD(void, UpdateDriverStateMsg, (), (override));
  MOCK_METHOD(void, UpdateFlagErrors, (), (override));
  MOCK_METHOD(void, UpdateDriverStateDataTimedOut, (), (override));

  MOCK_METHOD(std::vector<float>, GetSpeedCommands, (), (const, override));

  MOCK_METHOD(void, DiagnoseErrors, (diagnostic_updater::DiagnosticStatusWrapper &), (override));
  MOCK_METHOD(void, DiagnoseStatus, (diagnostic_updater::DiagnosticStatusWrapper &), (override));
  MOCK_METHOD(std::vector<DriverDiagnosticData>, CreateDriversDiagnosticData, (), (override));

  void SetHwCommandVelocity(const std::vector<double> & velocity)
  {
    hw_commands_velocities_ = velocity;
  }
  std::vector<double> GetHwCommandVelocity() const { return hw_commands_velocities_; }
  bool AreVelocityCommandsNearZero() { return UGVSystem::AreVelocityCommandsNearZero(); }
  bool UpdateUVPGuard(const bool e_stop) { return UGVSystem::UpdateUVPGuard(e_stop); }
  void SetUvpDriveWindows(const float drive_window_s, const std::uint8_t drive_windows)
  {
    uvp_drive_window_s_ = drive_window_s;
    uvp_drive_windows_ = drive_windows;
  }
  void SetHwStatePosition(const std::vector<double> & position) { hw_states_positions_ = position; }
  void SetHwStateVelocity(const std::vector<double> & velocity)
  {
    hw_states_velocities_ = velocity;
  }
  void SetHwStateEffort(const std::vector<double> & effort) { hw_states_efforts_ = effort; }
  void DiagnoseEStop(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    UGVSystem::DiagnoseEStop(status);
  }

  std::shared_ptr<husarion_ugv_hardware_interfaces_test::MockRobotDriver::NiceMock>
  GetMockRobotDriver()
  {
    return mock_robot_driver_;
  }

  std::shared_ptr<husarion_ugv_hardware_interfaces_test::MockGPIOController::NiceMock>
  GetMockGPIOController()
  {
    return mock_gpio_controller_;
  }

  std::shared_ptr<husarion_ugv_hardware_interfaces_test::MockEStop::NiceMock> GetMockEStop()
  {
    return mock_e_stop_;
  }

  void CallResetEStop() { ResetEStop(); }

  std::mutex & GetRobotDriverWriteMutex() { return *robot_driver_write_mtx_; }
  std::chrono::milliseconds GetControlLoopWatchdogTimeout() const
  {
    return control_loop_watchdog_timeout_;
  }

  bool HasSystemROSInterface() const { return system_ros_interface_ != nullptr; }
  bool CallbacksReachROSInterface()
  {
    std::lock_guard<std::mutex> lck(ros_interface_for_callbacks_mtx_);
    return ros_interface_for_callbacks_ != nullptr;
  }
  bool HasEStop() const { return e_stop_ != nullptr; }
  bool HasGPIOController() const { return gpio_controller_ != nullptr; }

  void TickCANopenResyncWatchdog(const bool data_timed_out)
  {
    UpdateCANopenResyncWatchdog(data_timed_out);
  }

  void EnableCANopenResyncWatchdog() { canopen_settings_.canopen_resync_watchdog = true; }

  const husarion_ugv_hardware_interfaces::CANopenSettings & GetCANopenSettings() const
  {
    return canopen_settings_;
  }

  std::chrono::seconds GetCANopenResyncWatchdogTimeout() const
  {
    return canopen_resync_watchdog_timeout_;
  }

  void SetPDOTimeoutOngoingSince(const std::chrono::steady_clock::time_point time_point)
  {
    pdo_timeout_ongoing_ = true;
    pdo_timeout_since_ = time_point;
  }

  using NiceMock = testing::NiceMock<MockUGVSystem>;

private:
  std::shared_ptr<husarion_ugv_hardware_interfaces_test::MockRobotDriver::NiceMock>
    mock_robot_driver_;
  std::shared_ptr<husarion_ugv_hardware_interfaces_test::MockGPIOController::NiceMock>
    mock_gpio_controller_;
  std::shared_ptr<husarion_ugv_hardware_interfaces_test::MockEStop::NiceMock> mock_e_stop_;
};

class TestUGVSystem : public ::testing::Test
{
public:
  TestUGVSystem()
  {
    ugv_system_ =
      std::make_shared<MockUGVSystem::NiceMock>(std::vector<std::string>{"fl", "fr", "rl", "rr"});

    hardware_info_ = husarion_ugv_hardware_interfaces_test::GenerateDefaultHardwareInfo();
  }

  // A failed ASSERT leaves the test before its own rclcpp::shutdown(), and the next init would
  // throw.
  ~TestUGVSystem()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

protected:
  std::shared_ptr<MockUGVSystem::NiceMock> ugv_system_;
  hardware_interface::HardwareInfo hardware_info_;
};

TEST_F(TestUGVSystem, OnInit)
{
  EXPECT_CALL(*ugv_system_, ReadCANopenSettingsDriverCANIDs()).Times(1);

  auto callback_return = ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_));

  EXPECT_EQ(callback_return, hardware_interface::CallbackReturn::SUCCESS);
}

TEST_F(TestUGVSystem, OnConfigure)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));

  EXPECT_CALL(*ugv_system_, DefineRobotDriver()).Times(1);
  EXPECT_CALL(*ugv_system_, ConfigureGPIOController()).Times(1);
  EXPECT_CALL(*ugv_system_, ConfigureEStop()).Times(1);
  EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), Activate()).Times(1);
  EXPECT_CALL(*ugv_system_->GetMockGPIOController(), QueryControlInterfaceIOStates()).Times(1);
  EXPECT_CALL(*ugv_system_->GetMockEStop(), ReadEStopState()).Times(1);
  auto callback_return = ugv_system_->on_configure(rclcpp_lifecycle::State());

  EXPECT_EQ(callback_return, hardware_interface::CallbackReturn::SUCCESS);

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, OnCleanup)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));

  EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), Deinitialize()).Times(1);
  auto callback_return = ugv_system_->on_cleanup(rclcpp_lifecycle::State());

  EXPECT_EQ(callback_return, hardware_interface::CallbackReturn::SUCCESS);

  rclcpp::shutdown();
}

namespace
{
std_srvs::srv::SetBool::Response::SharedPtr CallSetBool(
  const std::string & service_name, const bool data)
{
  auto node = std::make_shared<rclcpp::Node>("test_set_bool_client");
  auto client = node->create_client<std_srvs::srv::SetBool>(service_name);
  if (!client->wait_for_service(std::chrono::seconds(5))) {
    return nullptr;
  }
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = data;
  auto future = client->async_send_request(request);
  if (
    rclcpp::spin_until_future_complete(node, future, std::chrono::seconds(5)) !=
    rclcpp::FutureReturnCode::SUCCESS) {
    return nullptr;
  }
  return future.get();
}
}  // namespace

TEST_F(TestUGVSystem, SetBoolServicesAnswerTheGPIOWriteResult)
{
  using ::testing::Return;

  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));

  auto & gpio_controller = *ugv_system_->GetMockGPIOController();
  EXPECT_CALL(gpio_controller, FanEnable(true)).WillOnce(Return(false));
  EXPECT_CALL(gpio_controller, FanEnable(false)).WillOnce(Return(true));
  EXPECT_CALL(gpio_controller, AUXPowerEnable(false)).WillOnce(Return(false));
  ASSERT_EQ(
    ugv_system_->on_configure(rclcpp_lifecycle::State()),
    hardware_interface::CallbackReturn::SUCCESS);

  auto response = CallSetBool("hardware/fan_enable", true);
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_NE(response->message.find("hardware/fan_enable"), std::string::npos);

  response = CallSetBool("hardware/fan_enable", false);
  ASSERT_TRUE(response);
  EXPECT_TRUE(response->success);

  response = CallSetBool("hardware/aux_power_enable", false);
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);

  // Unchanged: it throws when the e-stop is not triggered, and the message says why.
  response = CallSetBool("hardware/motor_torque_enable", false);
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_NE(response->message.find("E-Stop is not triggered"), std::string::npos);

  ASSERT_EQ(
    ugv_system_->on_cleanup(rclcpp_lifecycle::State()),
    hardware_interface::CallbackReturn::SUCCESS);
  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, OnActivate)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));
  auto callback_return = ugv_system_->on_activate(rclcpp_lifecycle::State());

  EXPECT_EQ(callback_return, hardware_interface::CallbackReturn::SUCCESS);

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, OnDeactivate)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));
  ASSERT_NO_THROW(ugv_system_->on_activate(rclcpp_lifecycle::State()));

  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStop()).Times(1);
  auto callback_return = ugv_system_->on_deactivate(rclcpp_lifecycle::State());

  EXPECT_EQ(callback_return, hardware_interface::CallbackReturn::SUCCESS);

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, OnShutdown)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));

  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStop()).Times(1);
  EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), Deinitialize()).Times(1);
  auto callback_return = ugv_system_->on_shutdown(rclcpp_lifecycle::State());

  EXPECT_EQ(callback_return, hardware_interface::CallbackReturn::SUCCESS);

  rclcpp::shutdown();
}

void ExpectTeardownOrder(MockUGVSystem & ugv_system)
{
  // The driver is deinitialized once nothing can call into it, and the GPIO controller, which cuts
  // motor power when destroyed, goes after the driver.
  testing::InSequence sequence;
  // The e-stop refuses resets before the watchdog stops, so none can turn it on again. The ROS
  // interface goes before the GPIO monitor, so no service callback reads a stopped monitor.
  EXPECT_CALL(*ugv_system.GetMockEStop(), Close()).WillOnce(testing::Invoke([&]() {
    EXPECT_TRUE(ugv_system.HasSystemROSInterface());
  }));
  EXPECT_CALL(ugv_system.GetMockGPIOController()->GetMockGPIODriver(), GPIOMonitorDisable())
    .WillOnce(testing::Invoke([&]() { EXPECT_FALSE(ugv_system.HasSystemROSInterface()); }));
  EXPECT_CALL(*ugv_system.GetMockRobotDriver(), Deinitialize()).WillOnce(testing::Invoke([&]() {
    EXPECT_FALSE(ugv_system.HasSystemROSInterface());
    EXPECT_FALSE(ugv_system.HasEStop());
    EXPECT_TRUE(ugv_system.HasGPIOController());
  }));
}

TEST_F(TestUGVSystem, OnShutdownTearsDownCallersBeforeCallees)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));

  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStop());
  ExpectTeardownOrder(*ugv_system_);
  EXPECT_EQ(
    ugv_system_->on_shutdown(rclcpp_lifecycle::State()),
    hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_FALSE(ugv_system_->HasGPIOController());

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, OnCleanupTearsDownCallersBeforeCallees)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));

  ExpectTeardownOrder(*ugv_system_);
  EXPECT_EQ(
    ugv_system_->on_cleanup(rclcpp_lifecycle::State()),
    hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_FALSE(ugv_system_->HasGPIOController());

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, OnErrorTearsDownCallersBeforeCallees)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));

  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStop());
  ExpectTeardownOrder(*ugv_system_);
  EXPECT_EQ(
    ugv_system_->on_error(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_FALSE(ugv_system_->HasGPIOController());

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, OnErrorAndShutdownAfterConfigureFailedEarly)
{
  // The driver fails to initialize, so configure returns before the e-stop exists.
  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ON_CALL(*ugv_system_->GetMockRobotDriver(), Initialize())
    .WillByDefault(::testing::Throw(std::runtime_error("CAN bus not available")));
  ASSERT_EQ(
    ugv_system_->on_configure(rclcpp_lifecycle::State()),
    hardware_interface::CallbackReturn::ERROR);
  ASSERT_FALSE(ugv_system_->HasEStop());

  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStop()).Times(0);
  EXPECT_EQ(
    ugv_system_->on_error(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(
    ugv_system_->on_shutdown(rclcpp_lifecycle::State()),
    hardware_interface::CallbackReturn::SUCCESS);
}

TEST_F(TestUGVSystem, OnErrorTearsDownWhenTheTriggerFails)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));

  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStop())
    .WillOnce(::testing::Throw(std::runtime_error("GPIO write failed")));
  ExpectTeardownOrder(*ugv_system_);
  EXPECT_EQ(
    ugv_system_->on_error(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
  EXPECT_FALSE(ugv_system_->HasGPIOController());

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, GPIOEdgeCallbackDuringTeardown)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  // The edge callback runs on the GPIO monitor thread and on any SetPinValue() caller. One that
  // keeps firing while the component tears down must neither crash nor publish afterwards.
  std::function<void(const husarion_ugv_hardware_interfaces::GPIOInfo &)> edge_callback;
  ON_CALL(
    ugv_system_->GetMockGPIOController()->GetMockGPIODriver(),
    ConfigureEdgeEventCallback(testing::_))
    .WillByDefault(testing::SaveArg<0>(&edge_callback));
  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));
  ASSERT_TRUE(edge_callback);

  std::atomic_bool stop{false};
  std::atomic<int> fired{0};
  const husarion_ugv_hardware_interfaces::GPIOInfo info{
    husarion_ugv_hardware_interfaces::GPIOPin::FAN_SW, gpiod::line::direction::OUTPUT};
  auto firing = std::async(std::launch::async, [&]() {
    while (!stop) {
      edge_callback(info);
      fired++;
    }
  });
  // Declared after firing, so it stops the worker before firing waits for it, also when an
  // assertion below returns early.
  struct StopOnExit
  {
    std::atomic_bool & stop;
    ~StopOnExit() { stop = true; }
  } stop_on_exit{stop};

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (fired == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::yield();
  }
  ASSERT_GT(fired, 0) << "The edge callback did not run before the teardown.";
  ASSERT_TRUE(ugv_system_->CallbacksReachROSInterface());

  EXPECT_EQ(
    ugv_system_->on_shutdown(rclcpp_lifecycle::State()),
    hardware_interface::CallbackReturn::SUCCESS);
  stop = true;
  firing.get();
  EXPECT_FALSE(ugv_system_->HasSystemROSInterface());
  EXPECT_FALSE(ugv_system_->CallbacksReachROSInterface());
  // A callback after the teardown must not reach the destroyed interface.
  EXPECT_NO_THROW(edge_callback(info));

  rclcpp::shutdown();
}

TEST(TestSystemROSInterfaceDiagnostics, ThrowingTaskReportsStale)
{
  auto task = husarion_ugv_hardware_interfaces::SystemROSInterface::ReportStaleOnException(
    [](diagnostic_updater::DiagnosticStatusWrapper &) {
      throw std::runtime_error("driver deinitialized");
    });

  diagnostic_updater::DiagnosticStatusWrapper status;
  EXPECT_NO_THROW(task(status));
  EXPECT_EQ(status.level, diagnostic_updater::DiagnosticStatusWrapper::STALE);
  EXPECT_EQ(status.message, "Diagnostic task failed: driver deinitialized");
}

TEST(TestSystemROSInterfaceDiagnostics, TaskThatSucceedsIsUnchanged)
{
  auto task = husarion_ugv_hardware_interfaces::SystemROSInterface::ReportStaleOnException(
    [](diagnostic_updater::DiagnosticStatusWrapper & status) {
      status.summary(diagnostic_updater::DiagnosticStatusWrapper::WARN, "warn");
    });

  diagnostic_updater::DiagnosticStatusWrapper status;
  task(status);
  EXPECT_EQ(status.level, diagnostic_updater::DiagnosticStatusWrapper::WARN);
  EXPECT_EQ(status.message, "warn");
}

TEST_F(TestUGVSystem, OnError)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));

  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStop()).Times(1);
  EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), Deinitialize()).Times(1);
  auto callback_return = ugv_system_->on_error(rclcpp_lifecycle::State());

  EXPECT_EQ(callback_return, hardware_interface::CallbackReturn::SUCCESS);

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, ExportStateInterfacesInitialValues)
{
  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));

  const auto state_interfaces = ugv_system_->on_export_state_interfaces();
  const auto values = InterfaceValues(state_interfaces);

  ASSERT_EQ(values.size(), 12);
  for (const auto & prefix : {"fl", "fr", "rl", "rr"}) {
    for (const auto & interface :
         {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
          hardware_interface::HW_IF_EFFORT}) {
      const auto name = std::string(prefix) + "_wheel_joint/" + interface;
      ASSERT_EQ(values.count(name), 1) << name;
      EXPECT_TRUE(std::isnan(values.at(name))) << name;
    }
  }
}

TEST_F(TestUGVSystem, ExportStateInterfaces)
{
  std::vector<double> position = {1.0, 2.0, 3.0, 4.0};
  std::vector<double> velocity = {5.0, 6.0, 7.0, 8.0};
  std::vector<double> effort = {9.0, 10.0, 11.0, 12.0};

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));

  ugv_system_->SetHwStatePosition(position);
  ugv_system_->SetHwStateVelocity(velocity);
  ugv_system_->SetHwStateEffort(effort);

  const auto values = InterfaceValues(ugv_system_->on_export_state_interfaces());

  ASSERT_EQ(values.size(), 12);
  const std::vector<std::string> prefixes = {"fl", "fr", "rl", "rr"};
  for (std::size_t i = 0; i < prefixes.size(); i++) {
    const auto joint = prefixes[i] + "_wheel_joint/";
    EXPECT_DOUBLE_EQ(values.at(joint + hardware_interface::HW_IF_POSITION), position[i]);
    EXPECT_DOUBLE_EQ(values.at(joint + hardware_interface::HW_IF_VELOCITY), velocity[i]);
    EXPECT_DOUBLE_EQ(values.at(joint + hardware_interface::HW_IF_EFFORT), effort[i]);
  }
}

TEST_F(TestUGVSystem, ExportCommandInterfacesInitialValues)
{
  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));

  const auto values = InterfaceValues(ugv_system_->on_export_command_interfaces());

  ASSERT_EQ(values.size(), 4);
  for (const auto & prefix : {"fl", "fr", "rl", "rr"}) {
    const auto name = std::string(prefix) + "_wheel_joint/" + hardware_interface::HW_IF_VELOCITY;
    ASSERT_EQ(values.count(name), 1) << name;
    EXPECT_DOUBLE_EQ(values.at(name), 0.0) << name;
  }
}

TEST_F(TestUGVSystem, ExportCommandInterfaces)
{
  std::vector<double> velocity = {1.0, 2.0, 3.0, 4.0};

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));

  ugv_system_->SetHwCommandVelocity(velocity);

  const auto values = InterfaceValues(ugv_system_->on_export_command_interfaces());

  ASSERT_EQ(values.size(), 4);
  const std::vector<std::string> prefixes = {"fl", "fr", "rl", "rr"};
  for (std::size_t i = 0; i < prefixes.size(); i++) {
    EXPECT_DOUBLE_EQ(
      values.at(prefixes[i] + "_wheel_joint/" + hardware_interface::HW_IF_VELOCITY), velocity[i]);
  }
}

TEST_F(TestUGVSystem, ReadPublishesStatesToInterfaces)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  const auto state_interfaces = ugv_system_->on_export_state_interfaces();
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));
  ASSERT_NO_THROW(ugv_system_->on_activate(rclcpp_lifecycle::State()));

  const std::vector<double> position = {1.0, 2.0, 3.0, 4.0};
  const std::vector<double> velocity = {5.0, 6.0, 7.0, 8.0};
  const std::vector<double> effort = {9.0, 10.0, 11.0, 12.0};
  ugv_system_->SetHwStatePosition(position);
  ugv_system_->SetHwStateVelocity(velocity);
  ugv_system_->SetHwStateEffort(effort);

  ugv_system_->read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 0));

  const auto values = InterfaceValues(state_interfaces);
  const std::vector<std::string> prefixes = {"fl", "fr", "rl", "rr"};
  for (std::size_t i = 0; i < prefixes.size(); i++) {
    const auto joint = prefixes[i] + "_wheel_joint/";
    EXPECT_DOUBLE_EQ(values.at(joint + hardware_interface::HW_IF_POSITION), position[i]);
    EXPECT_DOUBLE_EQ(values.at(joint + hardware_interface::HW_IF_VELOCITY), velocity[i]);
    EXPECT_DOUBLE_EQ(values.at(joint + hardware_interface::HW_IF_EFFORT), effort[i]);
  }

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, ZeroVelocityCheckReadsCommandInterfaces)
{
  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  const auto command_interfaces = ugv_system_->on_export_command_interfaces();

  EXPECT_TRUE(ugv_system_->AreVelocityCommandsNearZero());

  // No write() in between: the e-stop reset must still see the controller's latest command.
  ASSERT_TRUE(command_interfaces.at(2)->set_value(0.5));
  EXPECT_FALSE(ugv_system_->AreVelocityCommandsNearZero());

  ASSERT_TRUE(command_interfaces.at(2)->set_value(0.0));
  EXPECT_TRUE(ugv_system_->AreVelocityCommandsNearZero());
}

TEST_F(TestUGVSystem, ZeroVelocityCheckRejectsNonFiniteCommands)
{
  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  const auto command_interfaces = ugv_system_->on_export_command_interfaces();

  for (const double cmd :
       {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()}) {
    ASSERT_TRUE(command_interfaces.at(1)->set_value(cmd));
    EXPECT_FALSE(ugv_system_->AreVelocityCommandsNearZero()) << "cmd: " << cmd;
  }

  ASSERT_TRUE(command_interfaces.at(1)->set_value(0.0));
  EXPECT_TRUE(ugv_system_->AreVelocityCommandsNearZero());
}

TEST_F(TestUGVSystem, WriteTakesCommandsFromInterfaces)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  const auto command_interfaces = ugv_system_->on_export_command_interfaces();

  // A command left from before configure must not reach the motors.
  for (const auto & command : command_interfaces) {
    ASSERT_TRUE(command->set_value(1.5));
  }
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));
  for (const auto & [name, value] : InterfaceValues(command_interfaces)) {
    EXPECT_DOUBLE_EQ(value, 0.0) << name;
  }

  std::map<std::string, double> commands = {
    {"fl_wheel_joint", 1.0},
    {"fr_wheel_joint", 2.0},
    {"rl_wheel_joint", 3.0},
    {"rr_wheel_joint", 4.0}};
  for (const auto & command : command_interfaces) {
    ASSERT_TRUE(command->set_value(commands.at(command->get_prefix_name())));
  }

  ugv_system_->write(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 0));

  EXPECT_EQ(ugv_system_->GetHwCommandVelocity(), std::vector<double>({1.0, 2.0, 3.0, 4.0}));

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, Read)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));
  ASSERT_NO_THROW(ugv_system_->on_activate(rclcpp_lifecycle::State()));

  EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), UpdateMotorsState()).Times(1);
  EXPECT_CALL(*ugv_system_, UpdateHwStates()).Times(1);
  EXPECT_CALL(*ugv_system_, UpdateMotorsStateDataTimedOut()).Times(1);
  EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), UpdateDriversState()).Times(1);
  EXPECT_CALL(*ugv_system_, UpdateDriverStateMsg()).Times(1);
  EXPECT_CALL(*ugv_system_, UpdateFlagErrors()).Times(1);
  EXPECT_CALL(*ugv_system_, UpdateDriverStateDataTimedOut()).Times(1);
  EXPECT_CALL(*ugv_system_->GetMockEStop(), ReadEStopState()).Times(1);

  auto callback_return = ugv_system_->read(
    rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 0));

  EXPECT_EQ(callback_return, hardware_interface::return_type::OK);

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, ReadKeepsDriverStateRate)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));
  ASSERT_NO_THROW(ugv_system_->on_activate(rclcpp_lifecycle::State()));

  int driver_state_updates = 0;
  ON_CALL(*ugv_system_, UpdateDriverStateMsg()).WillByDefault([&]() { ++driver_state_updates; });

  // 100 Hz reads up to 0.4 ms late for one second, 20 Hz driver state expected
  const int64_t start_ns = 1'000'000'000;
  for (int i = 0; i < 100; ++i) {
    const int64_t jitter_ns = (i % 3) * 200'000;
    ugv_system_->read(
      rclcpp::Time(start_ns + i * 10'000'000 + jitter_ns, RCL_STEADY_TIME),
      rclcpp::Duration(0, 10'000'000));
  }

  EXPECT_EQ(driver_state_updates, 20);

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, DiagnoseEStop)
{
  using husarion_ugv_hardware_interfaces::EStopLatchSource;
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  const auto e_stop_diagnostics =
    std::make_shared<husarion_ugv_hardware_interfaces::EStopDiagnostics>();
  ON_CALL(*ugv_system_->GetMockEStop(), GetDiagnostics())
    .WillByDefault(::testing::Return(e_stop_diagnostics));

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));

  const auto diagnose = [this]() -> diagnostic_msgs::msg::DiagnosticStatus {
    diagnostic_updater::DiagnosticStatusWrapper status;
    ugv_system_->DiagnoseEStop(status);
    return status;
  };
  const auto value_of = husarion_ugv_hardware_interfaces_test::GetDiagnosticValue;

  // A robot parked since boot or stopped by the driver is not a fault.
  auto status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("latched", value_of(status, "State"));

  e_stop_diagnostics->SetSource(EStopLatchSource::SOFTWARE);
  status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_THAT(value_of(status, "Source"), ::testing::HasSubstr("software"));

  e_stop_diagnostics->SetSource(EStopLatchSource::RELEASED);
  status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("released", value_of(status, "State"));

  // Only a stop by a device outside the driver asks for attention.
  e_stop_diagnostics->SetSource(EStopLatchSource::HARDWARE);
  e_stop_diagnostics->SetResetRefused("line stuck");
  status = diagnose();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_THAT(value_of(status, "Source"), ::testing::HasSubstr("hardware line"));
  EXPECT_EQ("line stuck", value_of(status, "Last refused reset"));

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, DiagnoseEStopWithoutState)
{
  diagnostic_updater::DiagnosticStatusWrapper status;
  ugv_system_->DiagnoseEStop(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::STALE, status.level);
}

TEST_F(TestUGVSystem, Write)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  const auto velocity = std::vector<float>{1.0, 2.0, 3.0, 4.0};

  // System is deactivated, no speed commands sent
  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));

  EXPECT_CALL(*ugv_system_->GetMockEStop(), ReadEStopState()).Times(1);
  EXPECT_CALL(*ugv_system_, GetSpeedCommands()).Times(0);
  EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), SendSpeedCommands(velocity)).Times(0);

  auto callback_return = ugv_system_->write(
    rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration(0, 0));

  EXPECT_EQ(callback_return, hardware_interface::return_type::OK);

  // System is activated, speed commands sent
  ugv_system_->set_lifecycle_state(
    rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "test_active"));

  ASSERT_NO_THROW(ugv_system_->on_activate(rclcpp_lifecycle::State()));

  EXPECT_CALL(*ugv_system_->GetMockEStop(), ReadEStopState()).Times(1);
  EXPECT_CALL(*ugv_system_, GetSpeedCommands()).WillOnce(::testing::Return(velocity));
  EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), SendSpeedCommands(velocity)).Times(1);

  callback_return = ugv_system_->write(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration(0, 0));

  EXPECT_EQ(callback_return, hardware_interface::return_type::OK);

  // System is activated, but e-stop was triggered
  EXPECT_CALL(*ugv_system_->GetMockEStop(), ReadEStopState()).WillOnce(::testing::Return(true));
  EXPECT_CALL(*ugv_system_, GetSpeedCommands()).Times(0);
  EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), SendSpeedCommands(velocity)).Times(0);

  callback_return = ugv_system_->write(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration(0, 0));

  EXPECT_EQ(callback_return, hardware_interface::return_type::OK);

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, WriteStopsAllMotorsOnNonFiniteCommand)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));
  ugv_system_->set_lifecycle_state(
    rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "test_active"));
  ASSERT_NO_THROW(ugv_system_->on_activate(rclcpp_lifecycle::State()));

  const auto zeros = std::vector<float>{0.0, 0.0, 0.0, 0.0};
  for (const float bad_cmd :
       {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity()}) {
    EXPECT_CALL(*ugv_system_, GetSpeedCommands())
      .WillOnce(::testing::Return(std::vector<float>{1.0, 2.0, bad_cmd, 4.0}));
    EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), SendSpeedCommands(zeros)).Times(1);

    EXPECT_EQ(
      ugv_system_->write(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration(0, 0)),
      hardware_interface::return_type::OK);
    ::testing::Mock::VerifyAndClearExpectations(ugv_system_->GetMockRobotDriver().get());
  }

  rclcpp::shutdown();
}

class TestUGVSystemActive : public TestUGVSystem
{
public:
  TestUGVSystemActive()
  {
    husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
    hardware_info_.hardware_parameters["max_write_pdo_cmds_errors_count"] = "2";
    ugv_system_->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_));
    ugv_system_->on_configure(rclcpp_lifecycle::State());
    ugv_system_->set_lifecycle_state(
      rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "test_active"));
    ugv_system_->on_activate(rclcpp_lifecycle::State());
    ON_CALL(*ugv_system_, GetSpeedCommands())
      .WillByDefault(::testing::Return(std::vector<float>{1.0, 2.0, 3.0, 4.0}));
  }

  ~TestUGVSystemActive() { rclcpp::shutdown(); }

protected:
  void Write() { ugv_system_->write(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration(0, 0)); }
};

TEST_F(TestUGVSystemActive, UnwrittenCommandsTriggerEStop)
{
  EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), SendSpeedCommands(::testing::_))
    .WillRepeatedly(::testing::Throw(std::runtime_error("the CANopen master does not run it")));

  // A single failed write is filtered.
  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStop()).Times(0);
  Write();
  ::testing::Mock::VerifyAndClearExpectations(ugv_system_->GetMockEStop().get());

  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStop()).Times(1);
  Write();
}

TEST_F(TestUGVSystemActive, WrittenCommandEndsARunOfFailedWrites)
{
  EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), SendSpeedCommands(::testing::_))
    .WillOnce(::testing::Throw(std::runtime_error("write failed")))
    .WillOnce(::testing::Return())
    .WillOnce(::testing::Throw(std::runtime_error("write failed")))
    .WillOnce(::testing::Return());
  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStop()).Times(0);

  for (int i = 0; i < 4; i++) {
    Write();
  }
}

TEST_F(TestUGVSystemActive, WriteMutexHeldByAResetDoesNotTriggerEStop)
{
  // An e-stop reset or a torque change holds the mutex while it writes to the motor controllers.
  std::promise<void> locked;
  std::promise<void> release;
  std::thread holder([&]() {
    std::lock_guard<std::mutex> lck(ugv_system_->GetRobotDriverWriteMutex());
    locked.set_value();
    release.get_future().wait();
  });
  locked.get_future().wait();

  EXPECT_CALL(*ugv_system_->GetMockRobotDriver(), SendSpeedCommands(::testing::_)).Times(0);
  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStop()).Times(0);
  for (int i = 0; i < 5; i++) {
    Write();
  }

  release.set_value();
  holder.join();
}

TEST_F(TestUGVSystemActive, ReadKicksTheSafetyWatchdog)
{
  EXPECT_CALL(*ugv_system_->GetMockGPIOController(), KickWatchdog()).Times(2);

  ugv_system_->read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 0));
  ugv_system_->read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 0));
}

TEST_F(TestUGVSystem, ControlLoopWatchdogTimeoutParameter)
{
  const std::vector<std::pair<std::string, int>> cases = {{"", 0},   {"100", 100}, {"0", 0},
                                                          {"-5", 0}, {"abc", 0},   {"50ms", 0}};
  for (const auto & [value, expected] : cases) {
    auto ugv_system =
      std::make_shared<MockUGVSystem::NiceMock>(std::vector<std::string>{"fl", "fr", "rl", "rr"});
    auto hardware_info = hardware_info_;
    if (!value.empty()) {
      hardware_info.hardware_parameters["control_loop_watchdog_timeout_ms"] = value;
    }
    ASSERT_NO_THROW(ugv_system->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)));
    EXPECT_EQ(ugv_system->GetControlLoopWatchdogTimeout(), std::chrono::milliseconds(expected))
      << "value '" << value << "'";
  }
}

class TestUGVSystemEStopResetFlags : public TestUGVSystem
{
protected:
  void SetUp() override
  {
    std::string pattern = (std::filesystem::temp_directory_path() / "estop_flags_XXXXXX").string();
    ASSERT_NE(mkdtemp(pattern.data()), nullptr);
    dir_ = pattern;
    hardware_info_.hardware_parameters["e_stop_reset_flags_dir"] = dir_.string();
    ON_CALL(*ugv_system_->GetMockGPIOController(), QueryControlInterfaceIOStates())
      .WillByDefault(
        ::testing::Return(std::unordered_map<husarion_ugv_hardware_interfaces::GPIOPin, bool>{
          {husarion_ugv_hardware_interfaces::GPIOPin::CHRG_SENSE, false}}));
  }

  void TearDown() override { std::filesystem::remove_all(dir_); }

  void Write(const std::string & name, const std::string & content)
  {
    std::ofstream file(dir_ / name);
    file << content;
  }

  void ConfigureActive()
  {
    ASSERT_EQ(
      ugv_system_->on_init(
        husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)),
      hardware_interface::CallbackReturn::SUCCESS);
    ASSERT_EQ(
      ugv_system_->on_configure(rclcpp_lifecycle::State()),
      hardware_interface::CallbackReturn::SUCCESS);
    ugv_system_->set_lifecycle_state(
      rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "test_active"));
  }

  std::filesystem::path dir_;
};

TEST_F(TestUGVSystemEStopResetFlags, InhibitRefusesBeforeTouchingTheEStop)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  const auto e_stop_diagnostics =
    std::make_shared<husarion_ugv_hardware_interfaces::EStopDiagnostics>();
  ON_CALL(*ugv_system_->GetMockEStop(), GetDiagnostics())
    .WillByDefault(::testing::Return(e_stop_diagnostics));
  ConfigureActive();
  Write("estop-reset-inhibit", "robot is being serviced\n");

  EXPECT_CALL(*ugv_system_->GetMockEStop(), ResetEStop()).Times(0);
  try {
    ugv_system_->CallResetEStop();
    ADD_FAILURE() << "the reset was not refused";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "E-stop reset refused: robot is being serviced");
  }
  EXPECT_EQ(
    e_stop_diagnostics->Get().last_refused_reset, "E-stop reset refused: robot is being serviced");

  rclcpp::shutdown();
}

TEST_F(TestUGVSystemEStopResetFlags, InhibitIsCheckedBeforeTheLifecycleState)
{
  ASSERT_EQ(
    ugv_system_->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)),
    hardware_interface::CallbackReturn::SUCCESS);
  Write("estop-reset-inhibit", "locked\n");

  try {
    ugv_system_->CallResetEStop();
    ADD_FAILURE() << "the reset was not refused";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "E-stop reset refused: locked");
  }
}

TEST_F(TestUGVSystemEStopResetFlags, RequiredPermission)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  hardware_info_.hardware_parameters["e_stop_reset_require_allow_file"] = "true";
  ConfigureActive();

  EXPECT_CALL(*ugv_system_->GetMockEStop(), ResetEStop()).Times(0);
  EXPECT_THROW(ugv_system_->CallResetEStop(), std::runtime_error);
  ::testing::Mock::VerifyAndClearExpectations(ugv_system_->GetMockEStop().get());

  Write("estop-reset-allowed", "");
  EXPECT_CALL(*ugv_system_->GetMockEStop(), ResetEStop()).Times(1);
  EXPECT_NO_THROW(ugv_system_->CallResetEStop());

  rclcpp::shutdown();
}

TEST_F(TestUGVSystemEStopResetFlags, NoFilesWithoutRequireResets)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  ConfigureActive();

  EXPECT_CALL(*ugv_system_->GetMockEStop(), ResetEStop()).Times(1);
  EXPECT_NO_THROW(ugv_system_->CallResetEStop());

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, EStopResetFlagsOffByDefault)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  ON_CALL(*ugv_system_->GetMockGPIOController(), QueryControlInterfaceIOStates())
    .WillByDefault(
      ::testing::Return(std::unordered_map<husarion_ugv_hardware_interfaces::GPIOPin, bool>{
        {husarion_ugv_hardware_interfaces::GPIOPin::CHRG_SENSE, false}}));
  ASSERT_EQ(
    ugv_system_->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)),
    hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(
    ugv_system_->on_configure(rclcpp_lifecycle::State()),
    hardware_interface::CallbackReturn::SUCCESS);
  ugv_system_->set_lifecycle_state(
    rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "test_active"));

  EXPECT_CALL(*ugv_system_->GetMockEStop(), ResetEStop()).Times(1);
  EXPECT_NO_THROW(ugv_system_->CallResetEStop());

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, EStopResetRequireAllowFileNeedsADirectory)
{
  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["e_stop_reset_require_allow_file"] = "true";
  EXPECT_EQ(
    ugv_system_->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
    hardware_interface::CallbackReturn::ERROR);

  hardware_info.hardware_parameters["e_stop_reset_flags_dir"] = "";
  EXPECT_EQ(
    ugv_system_->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
    hardware_interface::CallbackReturn::ERROR);
}

TEST_F(TestUGVSystem, EStopResetRequireAllowFileRejectsOtherValues)
{
  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["e_stop_reset_flags_dir"] = "/tmp";
  hardware_info.hardware_parameters["e_stop_reset_require_allow_file"] = "yes";
  EXPECT_EQ(
    ugv_system_->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
    hardware_interface::CallbackReturn::ERROR);
}

TEST_F(TestUGVSystem, CANopenOptInsOffByDefault)
{
  for (const auto & value : {"", "false"}) {
    auto ugv_system =
      std::make_shared<MockUGVSystem::NiceMock>(std::vector<std::string>{"fl", "fr", "rl", "rr"});
    auto hardware_info = hardware_info_;
    if (std::string(value) != "") {
      hardware_info.hardware_parameters["canopen_resync_watchdog"] = value;
      hardware_info.hardware_parameters["limit_tpdo_rates"] = value;
    }
    ASSERT_EQ(
      ugv_system->on_init(
        husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
      hardware_interface::CallbackReturn::SUCCESS);
    EXPECT_FALSE(ugv_system->GetCANopenSettings().canopen_resync_watchdog) << value;
    EXPECT_FALSE(ugv_system->GetCANopenSettings().limit_tpdo_rates) << value;

    // Without the watchdog a long timeout keeps the process running.
    ugv_system->SetPDOTimeoutOngoingSince(std::chrono::steady_clock::now() - std::chrono::hours(1));
    ugv_system->TickCANopenResyncWatchdog(true);
  }
}

TEST_F(TestUGVSystem, CANopenOptInsOn)
{
  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["canopen_resync_watchdog"] = "true";
  hardware_info.hardware_parameters["limit_tpdo_rates"] = "True";
  ASSERT_EQ(
    ugv_system_->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
    hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_TRUE(ugv_system_->GetCANopenSettings().canopen_resync_watchdog);
  EXPECT_TRUE(ugv_system_->GetCANopenSettings().limit_tpdo_rates);
}

TEST_F(TestUGVSystem, CANopenResyncWatchdogRestartsOnActivate)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["canopen_resync_watchdog"] = "true";
  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));

  // A timeout that was ongoing an hour ago, before a deactivate and a new activation, does not
  // count: the first timed out read after the activation starts a new count.
  ugv_system_->SetPDOTimeoutOngoingSince(std::chrono::steady_clock::now() - std::chrono::hours(1));
  ASSERT_NO_THROW(ugv_system_->on_activate(rclcpp_lifecycle::State()));
  ugv_system_->TickCANopenResyncWatchdog(true);
  ugv_system_->TickCANopenResyncWatchdog(true);

  rclcpp::shutdown();
}

namespace
{

husarion_ugv_msgs::msg::BatteryProtection UVPMsg()
{
  husarion_ugv_msgs::msg::BatteryProtection msg;
  msg.state = husarion_ugv_msgs::msg::BatteryProtection::STATE_UVP;
  msg.mode = husarion_ugv_msgs::msg::BatteryProtection::MODE_STOP;
  msg.reactions_enabled = true;
  msg.trip_id = 1;
  msg.trip_stamp.sec = 1000;
  return msg;
}

std::string ValueOf(const diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key)
{
  for (const auto & kv : status.values) {
    if (kv.key == key) {
      return kv.value;
    }
  }
  return std::string("<missing>");
}

}  // namespace

class TestUGVSystemUVP : public TestUGVSystem
{
protected:
  void Configure(const bool uvp_enable)
  {
    if (uvp_enable) {
      hardware_info_.hardware_parameters["uvp_enable"] = "true";
    }
    ON_CALL(*ugv_system_->GetMockEStop(), GetDiagnostics())
      .WillByDefault(::testing::Return(e_stop_diagnostics_));
    // The mock e-stop latches on a trigger and stays latched until the test releases it.
    ON_CALL(*ugv_system_->GetMockEStop(), ReadEStopState())
      .WillByDefault(::testing::Invoke([this]() { return latched_.load(); }));
    ON_CALL(*ugv_system_->GetMockEStop(), TriggerEStopFromUVP())
      .WillByDefault(::testing::Invoke([this]() {
        ++trigger_attempts_;
        if (refuse_triggers_ > 0) {
          --refuse_triggers_;
          return false;
        }
        latched_ = true;
        ++triggers_;
        return true;
      }));

    ASSERT_NO_THROW(ugv_system_->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
    ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));
    ASSERT_NO_THROW(ugv_system_->on_activate(rclcpp_lifecycle::State()));

    probe_node_ = std::make_shared<rclcpp::Node>("uvp_probe");
    protection_pub_ = probe_node_->create_publisher<husarion_ugv_msgs::msg::BatteryProtection>(
      "battery/protection", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  }

  // Runs the control loop at 100 Hz until the predicate holds or the timeout passes.
  bool ReadUntil(const std::function<bool()> & pred, const std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      ugv_system_->read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 10'000'000));
      if (pred()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  }

  diagnostic_msgs::msg::DiagnosticStatus DiagnoseEStop()
  {
    diagnostic_updater::DiagnosticStatusWrapper status;
    ugv_system_->DiagnoseEStop(status);
    return status;
  }

  std::shared_ptr<husarion_ugv_hardware_interfaces::EStopDiagnostics> e_stop_diagnostics_ =
    std::make_shared<husarion_ugv_hardware_interfaces::EStopDiagnostics>();
  std::atomic_bool latched_{false};
  std::atomic_int triggers_{0};
  std::atomic_int trigger_attempts_{0};
  // Triggers refused before the mock e-stop accepts one, as while a reset holds the e-stop.
  std::atomic_int refuse_triggers_{0};
  rclcpp::Node::SharedPtr probe_node_;
  rclcpp::Publisher<husarion_ugv_msgs::msg::BatteryProtection>::SharedPtr protection_pub_;
};

TEST_F(TestUGVSystemUVP, DisabledAddsNothing)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  Configure(false);
  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStop()).Times(0);
  EXPECT_CALL(*ugv_system_->GetMockEStop(), TriggerEStopFromUVP()).Times(0);

  ugv_system_->SetUvpDriveWindows(0.1f, 2);
  protection_pub_->publish(UVPMsg());
  EXPECT_FALSE(ReadUntil([this]() { return triggers_ > 0; }, std::chrono::milliseconds(1000)));
  EXPECT_EQ(0u, probe_node_->count_subscribers("/battery/protection"));
  EXPECT_EQ("<missing>", ValueOf(DiagnoseEStop(), "UVP"));

  rclcpp::shutdown();
}

TEST_F(TestUGVSystemUVP, GuardUpdateDoesNotAllocate)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  Configure(true);

  ugv_system_->UpdateUVPGuard(false);
  EXPECT_EQ(
    husarion_ugv_hardware_interfaces_test::CountAllocations(
      [this]() { ugv_system_->UpdateUVPGuard(false); }),
    0u);

  rclcpp::shutdown();
}

void ReconfigureAndTick(MockUGVSystem & ugv_system)
{
  ugv_system.SetPDOTimeoutOngoingSince(std::chrono::steady_clock::now() - std::chrono::hours(1));
  ugv_system.on_cleanup(rclcpp_lifecycle::State());
  ugv_system.on_configure(rclcpp_lifecycle::State());
  // read() runs while INACTIVE: the first timed out read on the fresh master starts a new count.
  ugv_system.TickCANopenResyncWatchdog(true);
  ugv_system.TickCANopenResyncWatchdog(true);
  // _Exit skips the leaked mock check that exit() would fail on in the forked process.
  std::_Exit(0);
}

TEST_F(TestUGVSystem, CANopenResyncWatchdogRestartsOnReconfigure)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["canopen_resync_watchdog"] = "true";
  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));
  EXPECT_EXIT(ReconfigureAndTick(*ugv_system_), ::testing::ExitedWithCode(0), "");

  rclcpp::shutdown();
}

TEST_F(TestUGVSystemUVP, TripsOnceAndReTriggersAfterTheDriveWindow)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  Configure(true);
  // The protection never releases the e-stop.
  EXPECT_CALL(*ugv_system_->GetMockEStop(), ResetEStop()).Times(0);

  ugv_system_->SetUvpDriveWindows(0.3f, 2);
  protection_pub_->publish(UVPMsg());
  ASSERT_TRUE(ReadUntil([this]() { return triggers_ > 0; }, std::chrono::milliseconds(3000)));
  EXPECT_EQ(1u, probe_node_->count_subscribers("/battery/protection"));

  // The same trip triggers once.
  EXPECT_FALSE(ReadUntil([this]() { return triggers_ > 1; }, std::chrono::milliseconds(500)));
  EXPECT_EQ("tripped, holding the e-stop", ValueOf(DiagnoseEStop(), "UVP"));

  // Released, and not through the reset service: the window opens all the same.
  latched_ = false;
  const auto released = std::chrono::steady_clock::now();
  ASSERT_TRUE(ReadUntil([this]() { return triggers_ > 1; }, std::chrono::milliseconds(2000)));
  EXPECT_GE(std::chrono::steady_clock::now() - released, std::chrono::milliseconds(290));
  EXPECT_TRUE(latched_);

  // Released again after the re-trigger: a new window.
  latched_ = false;
  ASSERT_TRUE(ReadUntil([this]() { return true; }, std::chrono::milliseconds(20)));
  EXPECT_NE("<missing>", ValueOf(DiagnoseEStop(), "UVP drive window remaining (s)"));
  ASSERT_TRUE(ReadUntil([this]() { return triggers_ > 2; }, std::chrono::milliseconds(2000)));

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, CANopenResyncWatchdog)
{
  ugv_system_->EnableCANopenResyncWatchdog();

  // A timeout that clears resets the watchdog - the next one starts counting from zero
  ugv_system_->SetPDOTimeoutOngoingSince(std::chrono::steady_clock::now() - std::chrono::hours(1));
  ugv_system_->TickCANopenResyncWatchdog(false);
  ugv_system_->TickCANopenResyncWatchdog(true);
  ugv_system_->TickCANopenResyncWatchdog(true);

  // A continuous timeout past the threshold exits the process
  ugv_system_->SetPDOTimeoutOngoingSince(std::chrono::steady_clock::now() - std::chrono::hours(1));
  EXPECT_EXIT(
    ugv_system_->TickCANopenResyncWatchdog(true),
    ::testing::ExitedWithCode(husarion_ugv_hardware_interfaces::kCANopenResyncWatchdogExitCode),
    "");
}

TEST_F(TestUGVSystem, CANopenResyncWatchdogTimeoutParameter)
{
  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["canopen_resync_watchdog"] = "true";
  hardware_info.hardware_parameters["canopen_resync_watchdog_timeout_s"] = "7200";
  ASSERT_EQ(
    ugv_system_->on_init(
      husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
    hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(ugv_system_->GetCANopenResyncWatchdogTimeout(), std::chrono::seconds(7200));

  // An hour of timeout is still below the configured two hours
  ugv_system_->SetPDOTimeoutOngoingSince(std::chrono::steady_clock::now() - std::chrono::hours(1));
  ugv_system_->TickCANopenResyncWatchdog(true);
}

TEST_F(TestUGVSystem, CANopenResyncWatchdogTimeoutInvalid)
{
  for (const auto & value : {"0", "-5", "45s", "soon", "99999999999"}) {
    auto ugv_system =
      std::make_shared<MockUGVSystem::NiceMock>(std::vector<std::string>{"fl", "fr", "rl", "rr"});
    auto hardware_info = hardware_info_;
    hardware_info.hardware_parameters["canopen_resync_watchdog"] = "true";
    hardware_info.hardware_parameters["canopen_resync_watchdog_timeout_s"] = value;
    ASSERT_EQ(
      ugv_system->on_init(
        husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)),
      hardware_interface::CallbackReturn::SUCCESS);
    EXPECT_EQ(ugv_system->GetCANopenResyncWatchdogTimeout(), std::chrono::seconds(30)) << value;
  }
}

void ReadWithHeartbeatTimeoutAndExit(MockUGVSystem & ugv_system)
{
  ugv_system.read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 0));
  // The count was ended, so a timed out read right after it starts a new one.
  ugv_system.TickCANopenResyncWatchdog(true);
  // _Exit skips the leaked mock check that exit() would fail on in the forked process.
  std::_Exit(0);
}

TEST_F(TestUGVSystem, CANopenResyncWatchdogIgnoresHeartbeatTimeouts)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  auto hardware_info = hardware_info_;
  hardware_info.hardware_parameters["canopen_resync_watchdog"] = "true";
  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));
  ASSERT_NO_THROW(ugv_system_->on_activate(rclcpp_lifecycle::State()));

  // Motor controllers without power stop their heartbeats. A restart cannot heal that, so it
  // must not end in a restart loop.
  ON_CALL(*ugv_system_->GetMockRobotDriver(), UpdateMotorsState())
    .WillByDefault(::testing::Throw(std::runtime_error("Motor controller heartbeat timeout.")));

  ugv_system_->SetPDOTimeoutOngoingSince(std::chrono::steady_clock::now() - std::chrono::hours(1));
  EXPECT_EXIT(ReadWithHeartbeatTimeoutAndExit(*ugv_system_), ::testing::ExitedWithCode(0), "");

  rclcpp::shutdown();
}

TEST_F(TestUGVSystemUVP, ReconfigureWithALatchedTripTriggersAgain)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  Configure(true);
  ugv_system_->SetUvpDriveWindows(60.0f, 2);
  protection_pub_->publish(UVPMsg());
  ASSERT_TRUE(ReadUntil([this]() { return triggers_ == 1; }, std::chrono::milliseconds(3000)));

  // No publisher across the reconfigure, so only the previous run's input could trigger.
  protection_pub_.reset();
  ASSERT_NO_THROW(ugv_system_->on_cleanup(rclcpp_lifecycle::State()));
  latched_ = false;
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));
  ASSERT_NO_THROW(ugv_system_->on_activate(rclcpp_lifecycle::State()));
  EXPECT_FALSE(ReadUntil([this]() { return triggers_ > 1; }, std::chrono::milliseconds(500)));
  EXPECT_EQ("not received yet", ValueOf(DiagnoseEStop(), "UVP data"));

  // The battery driver's latched message arrives on the new subscription and stops the robot.
  protection_pub_ = probe_node_->create_publisher<husarion_ugv_msgs::msg::BatteryProtection>(
    "battery/protection", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  ugv_system_->SetUvpDriveWindows(60.0f, 2);
  protection_pub_->publish(UVPMsg());
  ASSERT_TRUE(ReadUntil([this]() { return triggers_ == 2; }, std::chrono::milliseconds(3000)));
  EXPECT_NE("<missing>", ValueOf(DiagnoseEStop(), "UVP data age (s)"));

  rclcpp::shutdown();
}

TEST_F(TestUGVSystemUVP, NegativeTripStampDoesNotThrow)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  Configure(true);
  // rclcpp::Time refuses a negative stamp; the callback must still take the message.
  ugv_system_->SetUvpDriveWindows(60.0f, 2);
  auto msg = UVPMsg();
  msg.trip_stamp.sec = -5;
  protection_pub_->publish(msg);
  ASSERT_TRUE(ReadUntil([this]() { return triggers_ == 1; }, std::chrono::milliseconds(3000)));

  rclcpp::shutdown();
}

TEST_F(TestUGVSystemUVP, RefusedTriggerIsRetriedNextCycle)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  refuse_triggers_ = 2;
  Configure(true);
  ugv_system_->SetUvpDriveWindows(60.0f, 2);
  protection_pub_->publish(UVPMsg());
  ASSERT_TRUE(ReadUntil([this]() { return triggers_ == 1; }, std::chrono::milliseconds(3000)));
  EXPECT_EQ(3, trigger_attempts_.load());
  EXPECT_TRUE(latched_);
  EXPECT_EQ("1", ValueOf(DiagnoseEStop(), "UVP e-stop triggers"));

  // Accepted once: no more attempts for the same trip.
  EXPECT_FALSE(
    ReadUntil([this]() { return trigger_attempts_ > 3; }, std::chrono::milliseconds(300)));

  rclcpp::shutdown();
}

TEST_F(TestUGVSystemUVP, ReactionsOffNeverTrigger)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  Configure(true);
  ugv_system_->SetUvpDriveWindows(0.1f, 2);
  auto msg = UVPMsg();
  msg.reactions_enabled = false;
  protection_pub_->publish(msg);
  EXPECT_FALSE(ReadUntil([this]() { return triggers_ > 0; }, std::chrono::milliseconds(1000)));
  EXPECT_EQ("not tripped", ValueOf(DiagnoseEStop(), "UVP"));

  rclcpp::shutdown();
}

TEST_F(TestUGVSystemUVP, StaleProtectionDataIsAnError)
{
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();
  Configure(true);
  ugv_system_->SetUvpDriveWindows(60.0f, 2);
  auto msg = UVPMsg();
  msg.state = husarion_ugv_msgs::msg::BatteryProtection::STATE_OK;
  protection_pub_->publish(msg);
  ASSERT_TRUE(ReadUntil(
    [this]() { return ValueOf(DiagnoseEStop(), "UVP data age (s)") != "<missing>"; },
    std::chrono::milliseconds(3000)));
  EXPECT_NE(diagnostic_updater::DiagnosticStatusWrapper::ERROR, DiagnoseEStop().level);

  std::this_thread::sleep_for(std::chrono::milliseconds(3200));
  const auto status = DiagnoseEStop();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_THAT(status.message, ::testing::HasSubstr("stale"));

  rclcpp::shutdown();
}

TEST_F(TestUGVSystem, DiagnoseEStopLatchedByUVP)
{
  using husarion_ugv_hardware_interfaces::EStopLatchSource;
  husarion_ugv_hardware_interfaces_test::InitWithoutPeriodicDiagnostics();

  const auto e_stop_diagnostics =
    std::make_shared<husarion_ugv_hardware_interfaces::EStopDiagnostics>();
  ON_CALL(*ugv_system_->GetMockEStop(), GetDiagnostics())
    .WillByDefault(::testing::Return(e_stop_diagnostics));
  ASSERT_NO_THROW(ugv_system_->on_init(
    husarion_ugv_hardware_interfaces_test::MakeHardwareComponentParams(hardware_info_)));
  ASSERT_NO_THROW(ugv_system_->on_configure(rclcpp_lifecycle::State()));

  e_stop_diagnostics->SetSource(EStopLatchSource::UVP);
  diagnostic_updater::DiagnosticStatusWrapper status;
  ugv_system_->DiagnoseEStop(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_THAT(status.message, ::testing::HasSubstr("undervoltage"));

  rclcpp::shutdown();
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  // The death tests run after rclcpp and the mocks started threads
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  const auto result = RUN_ALL_TESTS();
  return result;
}
