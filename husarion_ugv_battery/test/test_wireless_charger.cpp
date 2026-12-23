// Copyright 2026 Husarion S.A.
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

#include <cmath>
#include <cstdint>
#include <memory>

#include "gtest/gtest.h"

#include "rclcpp/rclcpp.hpp"

#include "husarion_ugv_battery/wireless_charger.hpp"

using husarion_ugv_battery::WiboticInfoMsg;
using husarion_ugv_battery::WirelessCharger;

class TestWirelessCharger : public testing::Test
{
public:
  TestWirelessCharger()
  {
    node_ = std::make_shared<rclcpp::Node>("test_wireless_charger");
    charger_ = std::make_unique<WirelessCharger>(node_, WirelessCharger::Params{kTimeout, 0.2f});
  }

protected:
  void Receive(const float i_charger, const double receipt_s)
  {
    WiboticInfoMsg msg;
    msg.i_charger = i_charger;
    charger_->HandleMessage(msg, Time(receipt_s));
  }

  static rclcpp::Time Time(const double seconds)
  {
    return rclcpp::Time(static_cast<std::int64_t>(seconds * 1e9), RCL_ROS_TIME);
  }

  static constexpr double kTimeout = 3.0;

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<WirelessCharger> charger_;
};

TEST_F(TestWirelessCharger, NoData)
{
  charger_->Update(Time(10.0));

  EXPECT_FALSE(charger_->HasData());
  EXPECT_FALSE(charger_->IsCharging());
  EXPECT_TRUE(std::isnan(charger_->GetCurrent()));
  EXPECT_EQ("No data", charger_->GetStateName());
}

TEST_F(TestWirelessCharger, Charging)
{
  Receive(2.5f, 10.0);
  charger_->Update(Time(10.5));

  EXPECT_TRUE(charger_->HasData());
  EXPECT_TRUE(charger_->IsCharging());
  EXPECT_FLOAT_EQ(2.5f, charger_->GetCurrent());
  EXPECT_EQ("Charging", charger_->GetStateName());
}

TEST_F(TestWirelessCharger, IdleBelowThreshold)
{
  Receive(0.1f, 10.0);
  charger_->Update(Time(10.5));

  EXPECT_TRUE(charger_->HasData());
  EXPECT_FALSE(charger_->IsCharging());
  EXPECT_EQ("Idle", charger_->GetStateName());
}

TEST_F(TestWirelessCharger, NanCurrentIsNotCharging)
{
  Receive(std::nanf(""), 10.0);
  charger_->Update(Time(10.5));

  EXPECT_TRUE(charger_->HasData());
  EXPECT_FALSE(charger_->IsCharging());
}

TEST_F(TestWirelessCharger, StaleDataIsNotCharging)
{
  Receive(2.5f, 10.0);
  charger_->Update(Time(10.0 + kTimeout + 0.1));

  EXPECT_FALSE(charger_->HasData());
  EXPECT_FALSE(charger_->IsCharging());
  EXPECT_TRUE(std::isnan(charger_->GetCurrent()));
}

TEST_F(TestWirelessCharger, ClockSteppedBackIsNotFresh)
{
  Receive(2.5f, 10.0);
  charger_->Update(Time(5.0));

  EXPECT_FALSE(charger_->HasData());
  EXPECT_FALSE(charger_->IsCharging());
}

TEST_F(TestWirelessCharger, Hysteresis)
{
  // Below the start threshold, above half of it: not started.
  Receive(0.15f, 10.0);
  charger_->Update(Time(10.0));
  EXPECT_FALSE(charger_->IsCharging());

  Receive(0.2f, 11.0);
  charger_->Update(Time(11.0));
  EXPECT_TRUE(charger_->IsCharging());

  // Tapering current keeps charging down to half of the threshold.
  Receive(0.15f, 12.0);
  charger_->Update(Time(12.0));
  EXPECT_TRUE(charger_->IsCharging());

  Receive(0.09f, 13.0);
  charger_->Update(Time(13.0));
  EXPECT_FALSE(charger_->IsCharging());
}

TEST_F(TestWirelessCharger, ChargingStateLostWithData)
{
  Receive(2.5f, 10.0);
  charger_->Update(Time(10.0));
  ASSERT_TRUE(charger_->IsCharging());

  charger_->Update(Time(20.0));
  EXPECT_FALSE(charger_->IsCharging());

  // Back with fresh data, the start threshold applies again.
  Receive(0.15f, 21.0);
  charger_->Update(Time(21.0));
  EXPECT_FALSE(charger_->IsCharging());
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);

  auto run_tests = RUN_ALL_TESTS();

  rclcpp::shutdown();
  return run_tests;
}
