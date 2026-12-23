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
#include <limits>
#include <memory>
#include <string>
#include <thread>

#include "gtest/gtest.h"

#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/battery_state.hpp"

#include "husarion_ugv_msgs/msg/charging_status.hpp"
#include "husarion_ugv_msgs/msg/io_state.hpp"
#include "wibotic_msgs/msg/wibotic_info.hpp"

#include "husarion_ugv_battery/battery/adc_battery.hpp"
#include "husarion_ugv_battery/battery/battery.hpp"
#include "husarion_ugv_battery/battery_publisher/single_battery_publisher.hpp"
#include "husarion_ugv_utils/test/ros_test_utils.hpp"

using BatteryStateMsg = sensor_msgs::msg::BatteryState;
using ChargingStatusMsg = husarion_ugv_msgs::msg::ChargingStatus;
using IOStateMsg = husarion_ugv_msgs::msg::IOState;
using WiboticInfoMsg = wibotic_msgs::msg::WiboticInfo;

// A battery whose messages the test sets directly.
class FakeBattery : public husarion_ugv_battery::Battery
{
public:
  bool Present() override { return true; }
  void Update(const rclcpp::Time &, const husarion_ugv_battery::ChargerState &) override {}
  void Reset(const rclcpp::Time &) override {}
  float GetLoadCurrent() override { return load_current; }

  BatteryStateMsg & State() { return battery_state_; }
  void SetError(const std::string & msg) { SetErrorMsg(msg); }
  void SetWarning(const std::string & msg) { SetWarningMsg(msg); }
  ChargingStatusMsg & ChargingStatus() { return charging_status_; }

  float load_current = 0.0f;
};

std::string GetDiagnosticValue(
  const diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key)
{
  for (const auto & kv : status.values) {
    if (kv.key == key) {
      return kv.value;
    }
  }
  return "<missing>";
}

class SingleBatteryPublisherWrapper : public husarion_ugv_battery::SingleBatteryPublisher
{
public:
  using SingleBatteryPublisher::SingleBatteryPublisher;

  void DiagnoseErrors(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    SingleBatteryPublisher::DiagnoseErrors(status);
  }
  void DiagnoseStatus(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    SingleBatteryPublisher::DiagnoseStatus(status);
  }
  void SetChargerEnabled(const bool enabled) { charger_enabled_ = enabled; }
};

class TestSingleBatteryPublisher : public testing::Test
{
public:
  TestSingleBatteryPublisher();
  ~TestSingleBatteryPublisher() {}

protected:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<diagnostic_updater::Updater> diagnostic_updater_;
  rclcpp::Subscription<BatteryStateMsg>::SharedPtr battery_sub_;
  rclcpp::Subscription<BatteryStateMsg>::SharedPtr battery_1_sub_;

  std::shared_ptr<husarion_ugv_battery::Battery> battery_;
  std::shared_ptr<husarion_ugv_battery::BatteryPublisher> battery_publisher_;
  BatteryStateMsg::SharedPtr battery_state_;
  BatteryStateMsg::SharedPtr battery_1_state_;

  static constexpr double kBatteryTimeout = 0.2f;
};

TestSingleBatteryPublisher::TestSingleBatteryPublisher()
{
  husarion_ugv_battery::ADCBatteryParams params = {10, 10, 10, 10};
  battery_ = std::make_shared<husarion_ugv_battery::ADCBattery>(
    [&]() { return 1.6; }, [&]() { return 0.02; }, [&]() { return 1.6; }, [&]() { return 0.4; },
    params);

  node_ = std::make_shared<rclcpp::Node>("node");
  diagnostic_updater_ = std::make_shared<diagnostic_updater::Updater>(node_);
  battery_sub_ = node_->create_subscription<BatteryStateMsg>(
    "/battery/battery_status", 10,
    [&](const BatteryStateMsg::SharedPtr msg) { battery_state_ = msg; });
  battery_1_sub_ = node_->create_subscription<BatteryStateMsg>(
    "/_battery/battery_1_status_raw", 10,
    [&](const BatteryStateMsg::SharedPtr msg) { battery_1_state_ = msg; });
  battery_publisher_ = std::make_shared<husarion_ugv_battery::SingleBatteryPublisher>(
    node_, diagnostic_updater_, kBatteryTimeout, battery_);
}

TEST_F(TestSingleBatteryPublisher, CorrectTopicPublished)
{
  battery_publisher_->Publish();
  ASSERT_TRUE(husarion_ugv_utils::test_utils::WaitForMsg(
    node_, battery_state_, std::chrono::milliseconds(1000)));
  battery_publisher_->Publish();
  ASSERT_TRUE(husarion_ugv_utils::test_utils::WaitForMsg(
    node_, battery_1_state_, std::chrono::milliseconds(1000)));
}

// Publishes WiBotic data until the publisher reports the expected charging state.
bool WaitForWirelessCharging(
  const rclcpp::Node::SharedPtr & node,
  const std::shared_ptr<husarion_ugv_battery::BatteryPublisher> & publisher,
  ChargingStatusMsg::SharedPtr & charging_status, const float i_charger, const bool expected)
{
  auto wibotic_pub = node->create_publisher<WiboticInfoMsg>("wibotic_info", 10);
  WiboticInfoMsg msg;
  msg.i_charger = i_charger;
  for (int i = 0; i < 100; ++i) {
    wibotic_pub->publish(msg);
    rclcpp::spin_some(node);
    publisher->Publish();
    if (
      husarion_ugv_utils::test_utils::WaitForMsg(
        node, charging_status, std::chrono::milliseconds(50)) &&
      charging_status->charging == expected) {
      return true;
    }
  }
  return false;
}

class TestSingleBatteryPublisherWireless : public TestSingleBatteryPublisher
{
public:
  TestSingleBatteryPublisherWireless()
  {
    // The charge shunt reads 0 A, as when the wireless charger output bypasses it.
    husarion_ugv_battery::ADCBatteryParams params = {10, 10, 10, 10};
    battery_ = std::make_shared<husarion_ugv_battery::ADCBattery>(
      [&]() { return 1.5; }, [&]() { return 0.02; }, [&]() { return 1.6; }, [&]() { return 0.0; },
      params);
    // The base fixture's publisher registered its tasks with this pointer.
    diagnostic_updater_->removeByName("Battery errors");
    diagnostic_updater_->removeByName("Battery status");
    battery_publisher_ = std::make_shared<husarion_ugv_battery::SingleBatteryPublisher>(
      node_, diagnostic_updater_, kBatteryTimeout, battery_);
    battery_publisher_->EnableWirelessCharger({3.0, 0.1f});
    charging_status_sub_ = node_->create_subscription<ChargingStatusMsg>(
      "/battery/charging_status", 10,
      [&](const ChargingStatusMsg::SharedPtr msg) { charging_status_ = msg; });
  }

protected:
  rclcpp::Subscription<ChargingStatusMsg>::SharedPtr charging_status_sub_;
  ChargingStatusMsg::SharedPtr charging_status_;
};

TEST_F(TestSingleBatteryPublisherWireless, WirelessChargingReported)
{
  ASSERT_TRUE(WaitForWirelessCharging(node_, battery_publisher_, charging_status_, 2.5f, true));

  EXPECT_EQ(ChargingStatusMsg::WIRELESS, charging_status_->charger_type);
  EXPECT_FLOAT_EQ(2.5f, charging_status_->current);
  // The per battery current stays as measured.
  EXPECT_FLOAT_EQ(0.0f, charging_status_->current_battery_1);

  battery_publisher_->Publish();
  ASSERT_TRUE(husarion_ugv_utils::test_utils::WaitForMsg(
    node_, battery_state_, std::chrono::milliseconds(1000)));
  EXPECT_EQ(BatteryStateMsg::POWER_SUPPLY_STATUS_CHARGING, battery_state_->power_supply_status);
}

TEST_F(TestSingleBatteryPublisherWireless, IdleWirelessChargerIsDischarging)
{
  ASSERT_TRUE(WaitForWirelessCharging(node_, battery_publisher_, charging_status_, 0.0f, false));

  EXPECT_EQ(ChargingStatusMsg::UNKNOWN, charging_status_->charger_type);
  battery_publisher_->Publish();
  ASSERT_TRUE(husarion_ugv_utils::test_utils::WaitForMsg(
    node_, battery_state_, std::chrono::milliseconds(1000)));
  EXPECT_EQ(BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING, battery_state_->power_supply_status);
}

class TestSingleBatteryPublisherDiagnostics : public TestSingleBatteryPublisher
{
public:
  TestSingleBatteryPublisherDiagnostics()
  {
    fake_battery_ = std::make_shared<FakeBattery>();
    fake_battery_->State().power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING;
    fake_battery_->State().percentage = 0.8f;
    fake_battery_->ChargingStatus().current = 0.12f;
    fake_publisher_ = std::make_shared<SingleBatteryPublisherWrapper>(
      node_, diagnostic_updater_, 10.0, fake_battery_);
  }

  diagnostic_msgs::msg::DiagnosticStatus DiagnoseStatus()
  {
    diagnostic_updater::DiagnosticStatusWrapper status;
    fake_publisher_->DiagnoseStatus(status);
    return status;
  }

protected:
  std::shared_ptr<FakeBattery> fake_battery_;
  std::shared_ptr<SingleBatteryPublisherWrapper> fake_publisher_;
};

TEST_F(TestSingleBatteryPublisherDiagnostics, ChargeCurrent)
{
  auto status = DiagnoseStatus();
  EXPECT_FLOAT_EQ(0.12f, std::stof(GetDiagnosticValue(status, "Charge current (A)")));

  // The Roboteq fallback measures neither current.
  fake_battery_->ChargingStatus().current = std::numeric_limits<float>::quiet_NaN();
  fake_battery_->load_current = std::numeric_limits<float>::quiet_NaN();
  status = DiagnoseStatus();
  EXPECT_EQ("n/a", GetDiagnosticValue(status, "Charge current (A)"));
  EXPECT_EQ("n/a", GetDiagnosticValue(status, "Load current (A)"));
}

TEST_F(TestSingleBatteryPublisherDiagnostics, BatteryValues)
{
  fake_battery_->State().voltage = 38.5f;
  fake_battery_->State().temperature = 21.0f;
  fake_battery_->State().power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_GOOD;

  const auto status = DiagnoseStatus();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("unknown", GetDiagnosticValue(status, "Source"));
  EXPECT_FLOAT_EQ(38.5f, std::stof(GetDiagnosticValue(status, "Voltage (V)")));
  EXPECT_FLOAT_EQ(80.0f, std::stof(GetDiagnosticValue(status, "Percentage (%)")));
  EXPECT_FLOAT_EQ(21.0f, std::stof(GetDiagnosticValue(status, "Temperature (\u00B0C)")));
  EXPECT_EQ("Good", GetDiagnosticValue(status, "Health"));
}

TEST_F(TestSingleBatteryPublisherDiagnostics, LowBatteryWarns)
{
  fake_battery_->State().percentage = 0.15f;
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, DiagnoseStatus().level);

  // Still low while charging, until the pack passes the threshold.
  fake_battery_->State().power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_CHARGING;
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, DiagnoseStatus().level);
  fake_battery_->State().percentage = 0.45f;
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, DiagnoseStatus().level);

  // Unknown percentage is not low.
  fake_battery_->State().power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING;
  fake_battery_->State().percentage = std::numeric_limits<float>::quiet_NaN();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, DiagnoseStatus().level);
}

TEST_F(TestSingleBatteryPublisherDiagnostics, LowBatteryPercentageParameter)
{
  auto publisher = std::make_shared<SingleBatteryPublisherWrapper>(
    node_, diagnostic_updater_, 10.0, fake_battery_, 0.2f);

  fake_battery_->State().percentage = 0.3f;
  diagnostic_updater::DiagnosticStatusWrapper status;
  publisher->DiagnoseStatus(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
}

TEST_F(TestSingleBatteryPublisherDiagnostics, ChargerNotChargingWarns)
{
  fake_battery_->State().power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_NOT_CHARGING;
  const auto status = DiagnoseStatus();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("Plugged and not charging", GetDiagnosticValue(status, "Power supply status"));

  // A charger disabled on request does not charge on purpose.
  fake_publisher_->SetChargerEnabled(false);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, DiagnoseStatus().level);
}

TEST_F(TestSingleBatteryPublisherDiagnostics, LowAndNotChargingKeepsBothReasons)
{
  fake_battery_->State().percentage = 0.15f;
  fake_battery_->State().power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_NOT_CHARGING;
  const auto status = DiagnoseStatus();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("Battery low. Charger plugged in, but the battery is not charging.", status.message);
}

TEST_F(TestSingleBatteryPublisherDiagnostics, NearlyFullOnTheChargerIsNotAWarning)
{
  // The charge current tapers at the end of a charge, below the charging threshold.
  fake_battery_->State().power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_NOT_CHARGING;
  fake_battery_->State().percentage = 0.98f;
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, DiagnoseStatus().level);

  fake_battery_->State().percentage = 0.9f;
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, DiagnoseStatus().level);
}

TEST_F(TestSingleBatteryPublisherDiagnostics, ColdBatteryIsAWarning)
{
  // Data has to be fresh, or the errors task reports the missing data instead.
  fake_publisher_->Publish();

  fake_battery_->SetWarning("too cold");
  diagnostic_updater::DiagnosticStatusWrapper status;
  fake_publisher_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("too cold", GetDiagnosticValue(status, "Warning message"));

  fake_battery_->SetError("overheat");
  status.clearSummary();
  status.values.clear();
  fake_publisher_->DiagnoseErrors(status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
}

TEST_F(TestSingleBatteryPublisherDiagnostics, ChargerTypeWithoutWirelessCharger)
{
  fake_battery_->ChargingStatus().charger_type = ChargingStatusMsg::WIRED;
  const auto status = DiagnoseStatus();
  EXPECT_EQ("Wired", GetDiagnosticValue(status, "Charger type"));
  EXPECT_EQ("<missing>", GetDiagnosticValue(status, "Wireless charger"));
}

TEST_F(TestSingleBatteryPublisherDiagnostics, WiredChargerOnTheWirelessDockIsAnError)
{
  fake_publisher_->EnableWirelessCharger({3.0, 0.1f});

  auto io_state_pub = node_->create_publisher<IOStateMsg>(
    "hardware/io_state", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  IOStateMsg io_state;
  io_state.charger_connected = true;
  io_state_pub->publish(io_state);

  auto wibotic_pub = node_->create_publisher<WiboticInfoMsg>("wibotic_info", 10);
  WiboticInfoMsg wibotic_info;
  wibotic_info.i_charger = 2.0f;

  diagnostic_msgs::msg::DiagnosticStatus status;
  for (int i = 0; i < 100; ++i) {
    wibotic_pub->publish(wibotic_info);
    rclcpp::spin_some(node_);
    fake_publisher_->Publish();
    status = DiagnoseStatus();
    if (status.level == diagnostic_updater::DiagnosticStatusWrapper::ERROR) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_NE(std::string::npos, status.message.find("disconnect the wired charger"));
  EXPECT_EQ("Charging", GetDiagnosticValue(status, "Wireless charger"));
  EXPECT_FLOAT_EQ(2.0f, std::stof(GetDiagnosticValue(status, "Wireless charge current (A)")));
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);

  auto run_tests = RUN_ALL_TESTS();

  rclcpp::shutdown();
  return run_tests;
}
