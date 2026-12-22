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

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "husarion_ugv_hardware_interfaces/robot_system/robot_driver/canopen_manager.hpp"
#include "husarion_ugv_hardware_interfaces/robot_system/system_ros_interface.hpp"

#include "husarion_ugv_utils/test/ros_test_utils.hpp"
#include "utils/test_constants.hpp"

using BoolMsg = std_msgs::msg::Bool;
using RobotDriverStateMsg = husarion_ugv_msgs::msg::RobotDriverState;

class SystemROSInterfaceWrapper : public husarion_ugv_hardware_interfaces::SystemROSInterface
{
public:
  SystemROSInterfaceWrapper(const std::string & node_name) : SystemROSInterface(node_name) {}

  RobotDriverStateMsg & GetRobotDriverStateMsg() { return driver_state_msg_; }
  bool GetLastPublishedEStop() const { return last_published_e_stop_; }

  realtime_tools::RealtimePublisher<BoolMsg> & GetEStopStatePublisher()
  {
    return *realtime_e_stop_state_publisher_;
  }
};

class TestSystemROSInterface : public ::testing::Test
{
public:
  TestSystemROSInterface()
  {
    system_ros_interface_ = std::make_unique<SystemROSInterfaceWrapper>("hardware_controller");
  }

  ~TestSystemROSInterface() { system_ros_interface_.reset(); }

protected:
  std::unique_ptr<SystemROSInterfaceWrapper> system_ros_interface_;
};

TEST(TestSystemROSInterfaceInitialization, NodeCreation)
{
  using husarion_ugv_hardware_interfaces::SystemROSInterface;

  std::vector<std::string> node_names;
  const std::string system_node_name = "hardware_controller";
  const std::string system_node_name_with_ns = "/" + system_node_name;

  rclcpp::Node::SharedPtr test_node = std::make_shared<rclcpp::Node>("test_system_node");

  std::unique_ptr<SystemROSInterface> system_ros_interface;

  system_ros_interface = std::make_unique<SystemROSInterface>(system_node_name);

  node_names = test_node->get_node_names();
  ASSERT_TRUE(
    std::find(node_names.begin(), node_names.end(), system_node_name_with_ns) != node_names.end());

  system_ros_interface.reset();
  node_names = test_node->get_node_names();
  ASSERT_FALSE(
    std::find(node_names.begin(), node_names.end(), system_node_name_with_ns) != node_names.end());

  // Check if it is possible to create a node once again (if everything was cleaned up properly)
  system_ros_interface = std::make_unique<SystemROSInterface>(system_node_name);
  node_names = test_node->get_node_names();
  ASSERT_TRUE(
    std::find(node_names.begin(), node_names.end(), system_node_name_with_ns) != node_names.end());
}

TEST_F(TestSystemROSInterface, UpdateMsgErrorFlags)
{
  husarion_ugv_hardware_interfaces::DriverData data(
    husarion_ugv_hardware_interfaces_test::kDrivetrainSettings);

  husarion_ugv_hardware_interfaces::DriverState driver_state;
  driver_state.fault_flags = 0b00000001;
  driver_state.script_flags = 0b00000010;
  driver_state.runtime_stat_flag_channel_1 = 0b00001000;
  driver_state.runtime_stat_flag_channel_2 = 0b00000100;

  data.SetDriverState(driver_state, false);

  system_ros_interface_->UpdateMsgErrorFlags(
    husarion_ugv_hardware_interfaces::DriverNames::DEFAULT, data);

  const auto driver_state_msg = system_ros_interface_->GetRobotDriverStateMsg();

  EXPECT_TRUE(driver_state_msg.driver_states.at(0).state.fault_flag.overheat);
  EXPECT_TRUE(driver_state_msg.driver_states.at(0).state.script_flag.encoder_disconnected);
  EXPECT_TRUE(driver_state_msg.driver_states.at(0).state.channel_2_motor_runtime_error.loop_error);
  EXPECT_TRUE(
    driver_state_msg.driver_states.at(0).state.channel_1_motor_runtime_error.safety_stop_active);
}

TEST_F(TestSystemROSInterface, UpdateMsgDriversStates)
{
  husarion_ugv_hardware_interfaces::RoboteqDriverState state;

  const std::int16_t temp = 36;
  const std::int16_t heatsink_temp = 37;
  const std::uint16_t volt = 405;
  const std::int16_t battery_current_1 = 15;
  const std::int16_t battery_current_2 = 12;

  state.SetTemperature(temp);
  state.SetHeatsinkTemperature(heatsink_temp);
  state.SetVoltage(volt);
  state.SetBatteryCurrent1(battery_current_1);
  state.SetBatteryCurrent2(battery_current_2);

  system_ros_interface_->UpdateMsgDriversStates(
    husarion_ugv_hardware_interfaces::DriverNames::DEFAULT, state);

  const auto driver_state_msg = system_ros_interface_->GetRobotDriverStateMsg();

  EXPECT_FLOAT_EQ(
    static_cast<std::int16_t>(driver_state_msg.driver_states.at(0).state.temperature), temp);
  EXPECT_FLOAT_EQ(
    static_cast<std::int16_t>(driver_state_msg.driver_states.at(0).state.heatsink_temperature),
    heatsink_temp);
  EXPECT_FLOAT_EQ(
    static_cast<std::uint16_t>(driver_state_msg.driver_states.at(0).state.voltage * 10.0), volt);
  EXPECT_FLOAT_EQ(
    static_cast<std::int16_t>(driver_state_msg.driver_states.at(0).state.current * 10.0),
    (battery_current_1 + battery_current_2));
}

TEST_F(TestSystemROSInterface, UpdateMsgErrors)
{
  husarion_ugv_hardware_interfaces::CANErrors can_errors;
  can_errors.error = true;

  can_errors.write_pdo_cmds_error = true;
  can_errors.read_pdo_motor_states_error = false;
  can_errors.read_pdo_driver_state_error = false;

  husarion_ugv_hardware_interfaces::DriverCANErrors driver_can_errors;
  driver_can_errors.motor_states_data_timed_out = true;
  driver_can_errors.driver_state_data_timed_out = false;
  driver_can_errors.can_error = false;
  driver_can_errors.heartbeat_timeout = true;

  can_errors.driver_errors.emplace(
    husarion_ugv_hardware_interfaces::DriverNames::DEFAULT, driver_can_errors);

  system_ros_interface_->UpdateMsgErrors(can_errors);

  const auto driver_state_msg = system_ros_interface_->GetRobotDriverStateMsg();

  EXPECT_TRUE(driver_state_msg.error);

  EXPECT_TRUE(driver_state_msg.write_pdo_cmds_error);
  EXPECT_FALSE(driver_state_msg.read_pdo_motor_states_error);
  EXPECT_FALSE(driver_state_msg.read_pdo_driver_state_error);

  EXPECT_TRUE(driver_state_msg.driver_states.at(0).state.motor_states_data_timed_out);
  EXPECT_FALSE(driver_state_msg.driver_states.at(0).state.driver_state_data_timed_out);
  EXPECT_FALSE(driver_state_msg.driver_states.at(0).state.can_error);
  EXPECT_TRUE(driver_state_msg.driver_states.at(0).state.heartbeat_timeout);
}

TEST_F(TestSystemROSInterface, CreateDriverStateEntryInMsg)
{
  const auto driver_1_name = husarion_ugv_hardware_interfaces::DriverNames::DEFAULT;
  const auto driver_2_name = husarion_ugv_hardware_interfaces::DriverNames::FRONT;
  const auto driver_3_name = husarion_ugv_hardware_interfaces::DriverNames::REAR;

  auto & driver_state_msg = system_ros_interface_->GetRobotDriverStateMsg();

  ASSERT_EQ(driver_state_msg.driver_states.size(), 0);

  // check 3 different methods that can create a new entry in the message
  system_ros_interface_->UpdateMsgErrorFlags(
    driver_1_name, husarion_ugv_hardware_interfaces::DriverData(
                     husarion_ugv_hardware_interfaces_test::kDrivetrainSettings));
  system_ros_interface_->UpdateMsgDriversStates(driver_2_name, {});

  husarion_ugv_hardware_interfaces::CANErrors can_errors;
  can_errors.driver_errors.emplace(
    driver_3_name, husarion_ugv_hardware_interfaces::DriverCANErrors());
  system_ros_interface_->UpdateMsgErrors(can_errors);

  EXPECT_EQ(driver_state_msg.driver_states.size(), 3);
  EXPECT_EQ(
    driver_state_msg.driver_states.at(0).name,
    husarion_ugv_hardware_interfaces::DriverNamesToString(driver_1_name));
  EXPECT_EQ(
    driver_state_msg.driver_states.at(1).name,
    husarion_ugv_hardware_interfaces::DriverNamesToString(driver_2_name));
  EXPECT_EQ(
    driver_state_msg.driver_states.at(2).name,
    husarion_ugv_hardware_interfaces::DriverNamesToString(driver_3_name));
}

class TestSystemROSInterfaceEStop : public TestSystemROSInterface
{
public:
  TestSystemROSInterfaceEStop()
  {
    test_node_ = std::make_shared<rclcpp::Node>("test_e_stop_node");
    e_stop_sub_ = test_node_->create_subscription<BoolMsg>(
      "hardware/e_stop", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      [this](const BoolMsg::SharedPtr msg) { received_e_stop_ = msg->data; });
  }

protected:
  bool PublishEStopUntilReceived(const bool e_stop)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline) {
      system_ros_interface_->PublishEStopStateIfChanged(e_stop);
      husarion_ugv_utils::test_utils::SpinSome(test_node_);
      if (received_e_stop_.has_value() && received_e_stop_.value() == e_stop) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  }

  // try_lock() on a std::mutex the calling thread already owns is undefined behaviour.
  template <typename Call>
  void CallWithEStopPublisherLocked(Call call)
  {
    std::promise<void> locked;
    std::promise<void> release;
    auto & publisher = system_ros_interface_->GetEStopStatePublisher();

    std::thread holder([&]() {
      publisher.get_mutex().lock();
      locked.set_value();
      release.get_future().wait();
      publisher.get_mutex().unlock();
    });

    locked.get_future().wait();
    call();
    release.set_value();
    holder.join();
  }

  rclcpp::Node::SharedPtr test_node_;
  rclcpp::Subscription<BoolMsg>::SharedPtr e_stop_sub_;
  std::optional<bool> received_e_stop_;
};

TEST_F(TestSystemROSInterfaceEStop, EStopChangeRetriedAfterFailedTrylock)
{
  // Publish the initial state directly, as on_activate does, so the setup does not depend
  // on the on-change path this test is about
  system_ros_interface_->PublishEStopStateMsg(false);
  ASSERT_TRUE(PublishEStopUntilReceived(false));

  CallWithEStopPublisherLocked([this]() {
    system_ros_interface_->PublishEStopStateIfChanged(true);
    // The change was not published, so it must not be stored as the published value
    EXPECT_FALSE(system_ros_interface_->GetLastPublishedEStop());
  });

  EXPECT_TRUE(PublishEStopUntilReceived(true));
}

TEST_F(TestSystemROSInterfaceEStop, InitialEStopStateRetriedAfterFailedTrylock)
{
  // A failed first publish of the default value (false) must still be retried by the
  // on-change path, as the latched topic would otherwise never carry an e-stop state
  CallWithEStopPublisherLocked([this]() { system_ros_interface_->PublishEStopStateMsg(false); });

  EXPECT_TRUE(PublishEStopUntilReceived(false));
}

class TestSystemROSInterfaceServices : public TestSystemROSInterface
{
protected:
  template <class SrvT>
  typename SrvT::Response::SharedPtr Call(
    const std::string & service_name, const typename SrvT::Request::SharedPtr & request)
  {
    auto node = std::make_shared<rclcpp::Node>("test_service_client");
    auto client = node->template create_client<SrvT>(service_name);
    if (!client->wait_for_service(std::chrono::seconds(5))) {
      return nullptr;
    }
    auto future = client->async_send_request(request);
    if (
      rclcpp::spin_until_future_complete(node, future, std::chrono::seconds(5)) !=
      rclcpp::FutureReturnCode::SUCCESS) {
      return nullptr;
    }
    return future.get();
  }

  std_srvs::srv::SetBool::Response::SharedPtr CallSetBool(
    const std::string & service_name, const bool data)
  {
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = data;
    return Call<std_srvs::srv::SetBool>(service_name, request);
  }
};

TEST_F(TestSystemROSInterfaceServices, SetBoolCallbackTrueAnswersSuccess)
{
  bool received = false;
  system_ros_interface_->AddService<std_srvs::srv::SetBool, std::function<bool(bool)>>(
    "test/set_bool", [&received](const bool data) {
      received = data;
      return true;
    });

  const auto response = CallSetBool("test/set_bool", true);
  ASSERT_TRUE(response);
  EXPECT_TRUE(response->success);
  EXPECT_TRUE(response->message.empty());
  EXPECT_TRUE(received);
}

TEST_F(TestSystemROSInterfaceServices, SetBoolCallbackFalseAnswersFailure)
{
  system_ros_interface_->AddService<std_srvs::srv::SetBool, std::function<bool(bool)>>(
    "test/set_bool", [](const bool) { return false; });

  const auto response = CallSetBool("test/set_bool", true);
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_NE(response->message.find("test/set_bool"), std::string::npos);
  EXPECT_NE(response->message.find("to true"), std::string::npos);
}

TEST_F(TestSystemROSInterfaceServices, SetBoolCallbackThrowAnswersFailure)
{
  system_ros_interface_->AddService<std_srvs::srv::SetBool, std::function<bool(bool)>>(
    "test/set_bool", [](const bool) -> bool { throw std::runtime_error("pin busy"); });

  const auto response = CallSetBool("test/set_bool", false);
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "pin busy");
}

TEST_F(TestSystemROSInterfaceServices, TriggerCallbackAnswersSuccess)
{
  bool called = false;
  system_ros_interface_->AddService<std_srvs::srv::Trigger, std::function<void()>>(
    "test/trigger", [&called]() { called = true; });

  const auto response = Call<std_srvs::srv::Trigger>(
    "test/trigger", std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_TRUE(response);
  EXPECT_TRUE(response->success);
  EXPECT_TRUE(called);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);

  auto run_tests = RUN_ALL_TESTS();

  rclcpp::shutdown();
  return run_tests;
}
