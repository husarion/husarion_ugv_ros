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
#include <memory>
#include <stdexcept>
#include <string>

#include "gtest/gtest.h"

#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/battery_state.hpp"

#include "husarion_ugv_msgs/msg/charging_status.hpp"

#include "husarion_ugv_battery/battery/adc_battery.hpp"
#include "husarion_ugv_battery/battery/battery.hpp"
#include "husarion_ugv_battery/battery_publisher/dual_battery_publisher.hpp"
#include "husarion_ugv_utils/test/ros_test_utils.hpp"

using BatteryStateMsg = sensor_msgs::msg::BatteryState;
using ChargingStatusMsg = husarion_ugv_msgs::msg::ChargingStatus;

// A battery whose messages the test sets directly.
class FakeBattery : public husarion_ugv_battery::Battery
{
public:
  bool Present() override { return true; }
  void Update(const rclcpp::Time &, const husarion_ugv_battery::ChargerState & charger) override
  {
    last_charger = charger;
    if (throw_on_update) {
      throw std::runtime_error("read failed");
    }
  }
  void Reset(const rclcpp::Time &) override {}
  float GetLoadCurrent() override { return load_current; }
  bool DetectsWirelessCharging() const override { return detects_wireless_charging; }

  BatteryStateMsg & State() { return battery_state_; }
  ChargingStatusMsg & ChargingStatus() { return charging_status_; }

  float load_current = 0.0f;
  bool detects_wireless_charging = false;
  bool throw_on_update = false;
  husarion_ugv_battery::ChargerState last_charger;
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

class DualBatteryPublisherWrapper : public husarion_ugv_battery::DualBatteryPublisher
{
public:
  DualBatteryPublisherWrapper(
    const rclcpp::Node::SharedPtr & node,
    std::shared_ptr<diagnostic_updater::Updater> diagnostic_updater,
    std::shared_ptr<husarion_ugv_battery::Battery> & battery_1,
    std::shared_ptr<husarion_ugv_battery::Battery> & battery_2)
  : DualBatteryPublisher(node, diagnostic_updater, kBatteryTimeout, battery_1, battery_2)
  {
  }

  BatteryStateMsg MergeBatteryMsgs(
    const BatteryStateMsg & battery_msg_1, const BatteryStateMsg & battery_msg_2)
  {
    return DualBatteryPublisher::MergeBatteryMsgs(battery_msg_1, battery_msg_2);
  }

  std::uint8_t MergeBatteryPowerSupplyStatus(
    const BatteryStateMsg & battery_msg_1, const BatteryStateMsg & battery_msg_2) const
  {
    return DualBatteryPublisher::MergeBatteryPowerSupplyStatus(battery_msg_1, battery_msg_2);
  }

  void MergeBatteryPowerSupplyHealth(
    BatteryStateMsg & battery_msg, const BatteryStateMsg & battery_msg_1,
    const BatteryStateMsg & battery_msg_2)
  {
    return DualBatteryPublisher::MergeBatteryPowerSupplyHealth(
      battery_msg, battery_msg_1, battery_msg_2);
  }

  void Update() { DualBatteryPublisher::Update(); }
  void Reset() { DualBatteryPublisher::Reset(); }

  void DiagnoseErrors(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    DualBatteryPublisher::DiagnoseErrors(status);
  }
  void DiagnoseStatus(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    DualBatteryPublisher::DiagnoseStatus(status);
  }

  ChargingStatusMsg MergeChargingStatusMsgs(
    const ChargingStatusMsg & charging_status_msg_1,
    const ChargingStatusMsg & charging_status_msg_2)
  {
    return DualBatteryPublisher::MergeChargingStatusMsgs(
      charging_status_msg_1, charging_status_msg_2);
  }

private:
  static constexpr double kBatteryTimeout = 0.2;
};

class TestDualBatteryPublisher : public testing::Test
{
public:
  TestDualBatteryPublisher();
  ~TestDualBatteryPublisher() {}

  void TestMergeBatteryPowerSupplyStatus(
    const std::uint8_t battery_1_status, const std::uint8_t battery_2_status,
    const std::uint8_t expected_status);

protected:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<diagnostic_updater::Updater> diagnostic_updater_;
  rclcpp::Subscription<BatteryStateMsg>::SharedPtr battery_sub_;
  rclcpp::Subscription<BatteryStateMsg>::SharedPtr battery_1_sub_;
  rclcpp::Subscription<BatteryStateMsg>::SharedPtr battery_2_sub_;

  std::shared_ptr<husarion_ugv_battery::Battery> battery_1_;
  std::shared_ptr<husarion_ugv_battery::Battery> battery_2_;
  std::shared_ptr<DualBatteryPublisherWrapper> battery_publisher_;
  BatteryStateMsg::SharedPtr battery_state_;
  BatteryStateMsg::SharedPtr battery_1_state_;
  BatteryStateMsg::SharedPtr battery_2_state_;
};

TestDualBatteryPublisher::TestDualBatteryPublisher()
{
  husarion_ugv_battery::ADCBatteryParams params = {10, 10, 10, 10};
  battery_1_ = std::make_shared<husarion_ugv_battery::ADCBattery>(
    [&]() { return 1.6; }, [&]() { return 0.02; }, [&]() { return 1.6; }, [&]() { return 0.4; },
    params);
  battery_2_ = std::make_shared<husarion_ugv_battery::ADCBattery>(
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
  battery_2_sub_ = node_->create_subscription<BatteryStateMsg>(
    "/_battery/battery_2_status_raw", 10,
    [&](const BatteryStateMsg::SharedPtr msg) { battery_2_state_ = msg; });
  battery_publisher_ = std::make_shared<DualBatteryPublisherWrapper>(
    node_, diagnostic_updater_, battery_1_, battery_2_);
}

void TestDualBatteryPublisher::TestMergeBatteryPowerSupplyStatus(
  const std::uint8_t battery_1_status, const std::uint8_t battery_2_status,
  const std::uint8_t expected_status)
{
  BatteryStateMsg bat_1;
  BatteryStateMsg bat_2;

  bat_1.power_supply_status = battery_1_status;
  bat_2.power_supply_status = battery_2_status;
  auto power_supply_status = battery_publisher_->MergeBatteryPowerSupplyStatus(bat_1, bat_2);
  EXPECT_EQ(expected_status, power_supply_status);
}

TEST_F(TestDualBatteryPublisher, CorrectTopicPublished)
{
  battery_publisher_->Publish();
  ASSERT_TRUE(husarion_ugv_utils::test_utils::WaitForMsg(
    node_, battery_state_, std::chrono::milliseconds(1000)));
  battery_publisher_->Publish();
  ASSERT_TRUE(husarion_ugv_utils::test_utils::WaitForMsg(
    node_, battery_1_state_, std::chrono::milliseconds(1000)));
  battery_publisher_->Publish();
  ASSERT_TRUE(husarion_ugv_utils::test_utils::WaitForMsg(
    node_, battery_2_state_, std::chrono::milliseconds(1000)));
}

TEST_F(TestDualBatteryPublisher, MergeBatteryPowerSupplyStatusDischarging)
{
  TestMergeBatteryPowerSupplyStatus(
    BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING,
    BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING,
    BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING);
}

TEST_F(TestDualBatteryPublisher, MergeBatteryPowerSupplyStatusNotCharging)
{
  TestMergeBatteryPowerSupplyStatus(
    BatteryStateMsg::POWER_SUPPLY_STATUS_NOT_CHARGING,
    BatteryStateMsg::POWER_SUPPLY_STATUS_CHARGING,
    BatteryStateMsg::POWER_SUPPLY_STATUS_NOT_CHARGING);
}

TEST_F(TestDualBatteryPublisher, MergeBatteryPowerSupplyStatusCharging)
{
  TestMergeBatteryPowerSupplyStatus(
    BatteryStateMsg::POWER_SUPPLY_STATUS_CHARGING, BatteryStateMsg::POWER_SUPPLY_STATUS_FULL,
    BatteryStateMsg::POWER_SUPPLY_STATUS_CHARGING);
}

TEST_F(TestDualBatteryPublisher, MergeBatteryPowerSupplyStatusUnknown)
{
  TestMergeBatteryPowerSupplyStatus(
    BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN, BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING,
    BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN);
  TestMergeBatteryPowerSupplyStatus(
    BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN, BatteryStateMsg::POWER_SUPPLY_STATUS_FULL,
    BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN);
  TestMergeBatteryPowerSupplyStatus(
    BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING, BatteryStateMsg::POWER_SUPPLY_STATUS_FULL,
    BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN);
}

TEST_F(TestDualBatteryPublisher, MergeBatteryPowerSupplyHealthGood)
{
  BatteryStateMsg bat;
  BatteryStateMsg bat_1;
  BatteryStateMsg bat_2;

  bat_1.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_GOOD;
  bat_2.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_GOOD;
  battery_publisher_->MergeBatteryPowerSupplyHealth(bat, bat_1, bat_2);
  EXPECT_EQ(BatteryStateMsg::POWER_SUPPLY_HEALTH_GOOD, bat.power_supply_health);
}

TEST_F(TestDualBatteryPublisher, MergeBatteryPowerSupplyHealthDead)
{
  BatteryStateMsg bat;
  BatteryStateMsg bat_1;
  BatteryStateMsg bat_2;

  bat_1.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_DEAD;
  bat_1.voltage = -2.0f;
  bat_2.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERHEAT;
  battery_publisher_->MergeBatteryPowerSupplyHealth(bat, bat_1, bat_2);
  EXPECT_EQ(BatteryStateMsg::POWER_SUPPLY_HEALTH_DEAD, bat.power_supply_health);
  EXPECT_FLOAT_EQ(-2.0f, bat.voltage);
}

TEST_F(TestDualBatteryPublisher, MergeBatteryPowerSupplyHealthOverheat)
{
  BatteryStateMsg bat;
  BatteryStateMsg bat_1;
  BatteryStateMsg bat_2;

  bat_1.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERHEAT;
  bat_1.temperature = 50.0f;
  bat_2.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERVOLTAGE;
  battery_publisher_->MergeBatteryPowerSupplyHealth(bat, bat_1, bat_2);
  EXPECT_EQ(BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERHEAT, bat.power_supply_health);
  EXPECT_FLOAT_EQ(50.0f, bat.temperature);
}

TEST_F(TestDualBatteryPublisher, MergeBatteryPowerSupplyHealthOvervoltage)
{
  BatteryStateMsg bat;
  BatteryStateMsg bat_1;
  BatteryStateMsg bat_2;

  bat_1.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERVOLTAGE;
  bat_1.voltage = 50.0f;
  bat_2.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_COLD;
  battery_publisher_->MergeBatteryPowerSupplyHealth(bat, bat_1, bat_2);
  EXPECT_EQ(BatteryStateMsg::POWER_SUPPLY_HEALTH_OVERVOLTAGE, bat.power_supply_health);
  EXPECT_FLOAT_EQ(50.0f, bat.voltage);
}

TEST_F(TestDualBatteryPublisher, MergeBatteryPowerSupplyHealthCold)
{
  BatteryStateMsg bat;
  BatteryStateMsg bat_1;
  BatteryStateMsg bat_2;

  bat_1.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_COLD;
  bat_1.temperature = -15.0f;
  bat_2.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_UNKNOWN;
  battery_publisher_->MergeBatteryPowerSupplyHealth(bat, bat_1, bat_2);
  EXPECT_EQ(BatteryStateMsg::POWER_SUPPLY_HEALTH_COLD, bat.power_supply_health);
  EXPECT_FLOAT_EQ(-15.0f, bat.temperature);
}

TEST_F(TestDualBatteryPublisher, MergeBatteryPowerSupplyHealthUnknown)
{
  BatteryStateMsg bat;
  BatteryStateMsg bat_1;
  BatteryStateMsg bat_2;

  bat_1.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_UNKNOWN;
  bat_2.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_GOOD;
  battery_publisher_->MergeBatteryPowerSupplyHealth(bat, bat_1, bat_2);
  EXPECT_EQ(BatteryStateMsg::POWER_SUPPLY_HEALTH_UNKNOWN, bat.power_supply_health);
}

TEST_F(TestDualBatteryPublisher, MergeBatteryMsg)
{
  BatteryStateMsg bat_1;
  bat_1.voltage = 31.0;
  bat_1.temperature = 21.0;
  bat_1.current = 1.0;
  bat_1.percentage = 0.5;
  bat_1.design_capacity = 20.0;
  bat_1.charge = 2.0;
  bat_1.capacity = std::numeric_limits<float>::quiet_NaN();
  bat_1.cell_voltage = std::vector<float>(10, std::numeric_limits<float>::quiet_NaN());
  bat_1.cell_temperature = std::vector<float>(10, std::numeric_limits<float>::quiet_NaN());
  bat_1.power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN;
  bat_1.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_UNKNOWN;
  bat_1.power_supply_technology = BatteryStateMsg::POWER_SUPPLY_TECHNOLOGY_LION;
  bat_1.present = true;
  bat_1.location = "user_compartment";

  BatteryStateMsg bat_2;
  bat_2.voltage = 32.0;
  bat_2.temperature = 22.0;
  bat_2.current = 2.0;
  bat_2.percentage = 0.6;
  bat_2.design_capacity = 20.0;
  bat_2.charge = 3.0;
  bat_2.capacity = std::numeric_limits<float>::quiet_NaN();
  bat_2.cell_voltage = std::vector<float>(10, std::numeric_limits<float>::quiet_NaN());
  bat_2.cell_temperature = std::vector<float>(10, std::numeric_limits<float>::quiet_NaN());
  bat_2.power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN;
  bat_2.power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_UNKNOWN;
  bat_2.power_supply_technology = BatteryStateMsg::POWER_SUPPLY_TECHNOLOGY_LION;
  bat_2.present = true;
  bat_2.location = "user_compartment";

  auto bat = battery_publisher_->MergeBatteryMsgs(bat_1, bat_2);

  EXPECT_FLOAT_EQ(31.5, bat.voltage);
  EXPECT_FLOAT_EQ(21.5, bat.temperature);
  EXPECT_FLOAT_EQ(3.0, bat.current);
  EXPECT_FLOAT_EQ(0.55, bat.percentage);
  EXPECT_FLOAT_EQ(40.0, bat.design_capacity);
  EXPECT_FLOAT_EQ(5.0, bat.charge);
  EXPECT_TRUE(std::isnan(bat.capacity));
  EXPECT_EQ(size_t(10), bat.cell_voltage.size());
  EXPECT_EQ(size_t(10), bat.cell_temperature.size());
  EXPECT_EQ(BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN, bat.power_supply_status);
  EXPECT_EQ(BatteryStateMsg::POWER_SUPPLY_HEALTH_UNKNOWN, bat.power_supply_health);
  EXPECT_EQ(BatteryStateMsg::POWER_SUPPLY_TECHNOLOGY_LION, bat.power_supply_technology);
  EXPECT_TRUE(bat.present);
  EXPECT_EQ("user_compartment", bat.location);
}

TEST_F(TestDualBatteryPublisher, MergeChargingStatusMsgsCharging)
{
  ChargingStatusMsg charging_status_1;
  charging_status_1.charging = true;

  ChargingStatusMsg charging_status_2;
  charging_status_2.charging = true;

  auto merged_charging_status = battery_publisher_->MergeChargingStatusMsgs(
    charging_status_1, charging_status_2);

  EXPECT_TRUE(merged_charging_status.charging);
}

TEST_F(TestDualBatteryPublisher, MergeChargingStatusMsgsChargingMismatch)
{
  ChargingStatusMsg charging_status_1;
  charging_status_1.charging = true;

  ChargingStatusMsg charging_status_2;
  charging_status_2.charging = false;

  auto merged_charging_status = battery_publisher_->MergeChargingStatusMsgs(
    charging_status_1, charging_status_2);

  EXPECT_FALSE(merged_charging_status.charging);
}

TEST_F(TestDualBatteryPublisher, MergeChargingStatusMsgsCurrent)
{
  const auto current_bat_1 = 0.7;
  const auto current_bat_2 = 0.3;

  ChargingStatusMsg charging_status_1;
  charging_status_1.current = current_bat_1;
  charging_status_1.charger_type = ChargingStatusMsg::WIRED;

  ChargingStatusMsg charging_status_2;
  charging_status_2.current = current_bat_2;
  charging_status_2.charger_type = ChargingStatusMsg::WIRED;

  auto merged_charging_status = battery_publisher_->MergeChargingStatusMsgs(
    charging_status_1, charging_status_2);

  EXPECT_FLOAT_EQ(current_bat_1 + current_bat_2, merged_charging_status.current);
  EXPECT_FLOAT_EQ(current_bat_1, merged_charging_status.current_battery_1);
  EXPECT_FLOAT_EQ(current_bat_2, merged_charging_status.current_battery_2);
}

TEST_F(TestDualBatteryPublisher, MergeChargingStatusMsgsChargerType)
{
  ChargingStatusMsg charging_status_1;
  charging_status_1.charger_type = ChargingStatusMsg::WIRED;

  ChargingStatusMsg charging_status_2;
  charging_status_2.charger_type = ChargingStatusMsg::WIRED;

  auto merged_charging_status = battery_publisher_->MergeChargingStatusMsgs(
    charging_status_1, charging_status_2);

  EXPECT_EQ(ChargingStatusMsg::WIRED, merged_charging_status.charger_type);
}

TEST_F(TestDualBatteryPublisher, MergeChargingStatusMsgsChargerTypeMismatch)
{
  ChargingStatusMsg charging_status_1;
  charging_status_1.charger_type = ChargingStatusMsg::WIRED;

  ChargingStatusMsg charging_status_2;
  charging_status_2.charger_type = ChargingStatusMsg::WIRELESS;

  auto merged_charging_status = battery_publisher_->MergeChargingStatusMsgs(
    charging_status_1, charging_status_2);

  EXPECT_EQ(ChargingStatusMsg::UNKNOWN, merged_charging_status.charger_type);
}

class TestDualBatteryPublisherDiagnostics : public testing::Test
{
public:
  TestDualBatteryPublisherDiagnostics()
  {
    node_ = std::make_shared<rclcpp::Node>("node");
    diagnostic_updater_ = std::make_shared<diagnostic_updater::Updater>(node_);
    fake_battery_1_ = std::make_shared<FakeBattery>();
    fake_battery_2_ = std::make_shared<FakeBattery>();
    for (const auto & battery : {fake_battery_1_, fake_battery_2_}) {
      battery->State().power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_CHARGING;
      battery->State().percentage = 0.8f;
    }
    fake_battery_1_->ChargingStatus().current = 1.5f;
    fake_battery_2_->ChargingStatus().current = 0.5f;
    battery_1_ = fake_battery_1_;
    battery_2_ = fake_battery_2_;
    battery_publisher_ = std::make_shared<DualBatteryPublisherWrapper>(
      node_, diagnostic_updater_, battery_1_, battery_2_);
  }

  diagnostic_msgs::msg::DiagnosticStatus DiagnoseStatus()
  {
    diagnostic_updater::DiagnosticStatusWrapper status;
    battery_publisher_->DiagnoseStatus(status);
    return status;
  }

protected:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<diagnostic_updater::Updater> diagnostic_updater_;
  std::shared_ptr<FakeBattery> fake_battery_1_;
  std::shared_ptr<FakeBattery> fake_battery_2_;
  std::shared_ptr<husarion_ugv_battery::Battery> battery_1_;
  std::shared_ptr<husarion_ugv_battery::Battery> battery_2_;
  std::shared_ptr<DualBatteryPublisherWrapper> battery_publisher_;
};

TEST_F(TestDualBatteryPublisherDiagnostics, WirelessDetectionOnOnePackHoldsBoth)
{
  fake_battery_1_->detects_wireless_charging = true;
  battery_publisher_->Update();
  EXPECT_FALSE(fake_battery_2_->last_charger.wireless_charging);

  battery_publisher_->Update();
  EXPECT_TRUE(fake_battery_1_->last_charger.wireless_charging);
  EXPECT_TRUE(fake_battery_2_->last_charger.wireless_charging);

  fake_battery_1_->detects_wireless_charging = false;
  battery_publisher_->Update();
  battery_publisher_->Update();
  EXPECT_FALSE(fake_battery_1_->last_charger.wireless_charging);
  EXPECT_FALSE(fake_battery_2_->last_charger.wireless_charging);
}

TEST_F(TestDualBatteryPublisherDiagnostics, ResetClearsWirelessDetection)
{
  fake_battery_1_->detects_wireless_charging = true;
  battery_publisher_->Update();
  fake_battery_1_->detects_wireless_charging = false;
  battery_publisher_->Reset();
  battery_publisher_->Update();
  EXPECT_FALSE(fake_battery_2_->last_charger.wireless_charging);
}

TEST_F(TestDualBatteryPublisherDiagnostics, FailedUpdateClearsWirelessDetection)
{
  fake_battery_1_->detects_wireless_charging = true;
  battery_publisher_->Update();
  fake_battery_1_->throw_on_update = true;
  EXPECT_THROW(battery_publisher_->Update(), std::runtime_error);
  fake_battery_1_->detects_wireless_charging = false;
  fake_battery_1_->throw_on_update = false;
  battery_publisher_->Update();
  EXPECT_FALSE(fake_battery_2_->last_charger.wireless_charging);
}

TEST_F(TestDualBatteryPublisherDiagnostics, FailedPackKeepsTheOtherPacksDetection)
{
  battery_publisher_->SetUpdateEveryBattery(true);
  fake_battery_1_->detects_wireless_charging = true;
  fake_battery_2_->throw_on_update = true;
  EXPECT_THROW(battery_publisher_->Update(), std::runtime_error);

  fake_battery_2_->throw_on_update = false;
  battery_publisher_->Update();
  EXPECT_TRUE(fake_battery_2_->last_charger.wireless_charging);
}

TEST_F(TestDualBatteryPublisherDiagnostics, FailedPackDetectionIsDropped)
{
  battery_publisher_->SetUpdateEveryBattery(true);
  fake_battery_1_->detects_wireless_charging = true;
  battery_publisher_->Update();
  fake_battery_1_->throw_on_update = true;
  EXPECT_THROW(battery_publisher_->Update(), std::runtime_error);
  EXPECT_THROW(battery_publisher_->Update(), std::runtime_error);
  EXPECT_FALSE(fake_battery_2_->last_charger.wireless_charging);
}

TEST_F(TestDualBatteryPublisherDiagnostics, ChargerTypeIsTheMergedOne)
{
  fake_battery_1_->ChargingStatus().charger_type = ChargingStatusMsg::WIRELESS;
  fake_battery_2_->ChargingStatus().charger_type = ChargingStatusMsg::UNKNOWN;
  EXPECT_EQ("None", GetDiagnosticValue(DiagnoseStatus(), "Charger type"));
}

TEST_F(TestDualBatteryPublisherDiagnostics, ChargeCurrent)
{
  const auto status = DiagnoseStatus();
  EXPECT_FLOAT_EQ(2.0f, std::stof(GetDiagnosticValue(status, "Charge current total (A)")));
  EXPECT_FLOAT_EQ(1.5f, std::stof(GetDiagnosticValue(status, "Charge current battery 1 (A)")));
  EXPECT_FLOAT_EQ(0.5f, std::stof(GetDiagnosticValue(status, "Charge current battery 2 (A)")));
}

TEST_F(TestDualBatteryPublisherDiagnostics, PerPackValues)
{
  fake_battery_1_->State().voltage = 38.0f;
  fake_battery_2_->State().voltage = 39.0f;
  fake_battery_2_->State().power_supply_health = BatteryStateMsg::POWER_SUPPLY_HEALTH_COLD;

  const auto status = DiagnoseStatus();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_FLOAT_EQ(38.0f, std::stof(GetDiagnosticValue(status, "Battery 1 voltage (V)")));
  EXPECT_FLOAT_EQ(39.0f, std::stof(GetDiagnosticValue(status, "Battery 2 voltage (V)")));
  EXPECT_FLOAT_EQ(80.0f, std::stof(GetDiagnosticValue(status, "Battery 1 percentage (%)")));
  EXPECT_EQ("Cold", GetDiagnosticValue(status, "Battery 2 health"));
}

TEST_F(TestDualBatteryPublisherDiagnostics, StatusMismatchWarns)
{
  fake_battery_2_->State().power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING;
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, DiagnoseStatus().level);
}

TEST_F(TestDualBatteryPublisherDiagnostics, OnePackFullWhileTheOtherChargesIsOK)
{
  fake_battery_2_->State().power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_FULL;
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, DiagnoseStatus().level);
}

TEST_F(TestDualBatteryPublisherDiagnostics, OneLowPackWarns)
{
  for (const auto & battery : {fake_battery_1_, fake_battery_2_}) {
    battery->State().power_supply_status = BatteryStateMsg::POWER_SUPPLY_STATUS_DISCHARGING;
  }
  fake_battery_2_->State().percentage = 0.1f;
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, DiagnoseStatus().level);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);

  auto run_tests = RUN_ALL_TESTS();

  rclcpp::shutdown();
  return run_tests;
}
