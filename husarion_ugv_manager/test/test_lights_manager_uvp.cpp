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

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

#include "husarion_ugv_msgs/msg/battery_protection.hpp"
#include "husarion_ugv_msgs/msg/led_animation.hpp"
#include "husarion_ugv_msgs/srv/set_led_animation.hpp"

#include <husarion_ugv_manager/lights_manager_node.hpp>

using BatteryProtectionMsg = husarion_ugv_msgs::msg::BatteryProtection;
using LEDAnimationMsg = husarion_ugv_msgs::msg::LEDAnimation;
using SetLEDAnimationSrv = husarion_ugv_msgs::srv::SetLEDAnimation;

class LightsManagerNodeWrapper : public husarion_ugv_manager::LightsManagerNode
{
public:
  LightsManagerNodeWrapper(const std::string & node_name, const rclcpp::NodeOptions & options)
  : LightsManagerNode(node_name, options)
  {
  }

  BT::Blackboard::Ptr GetLightsTreeBlackboard()
  {
    return this->lights_tree_manager_->GetBlackboard();
  }

  void SetUvpDriveWindowS(const float drive_window_s) { uvp_drive_window_s_ = drive_window_s; }
};

class TestLightsManagerUVP : public testing::Test
{
protected:
  TestLightsManagerUVP()
  {
    bt_project_path_ = testing::TempDir() + "test_lights_uvp_bt.btproj";
    std::ofstream(bt_project_path_) << R"(
      <root BTCPP_format="4" project_name="Test">
        <BehaviorTree ID="Lights">
          <AlwaysSuccess/>
        </BehaviorTree>
      </root>
    )";

    rclcpp::NodeOptions options;
    options.parameter_overrides({
      rclcpp::Parameter("bt_project_path", bt_project_path_),
      rclcpp::Parameter("plugin_libs", std::vector<std::string>{}),
      rclcpp::Parameter("ros_plugin_libs", std::vector<std::string>{}),
      rclcpp::Parameter("uvp_enable", true),
    });
    node_ = std::make_shared<LightsManagerNodeWrapper>("test_lights_uvp", options);
    set_animation_server_ = node_->create_service<SetLEDAnimationSrv>(
      "lights/set_animation", [this](
                                const SetLEDAnimationSrv::Request::SharedPtr request,
                                SetLEDAnimationSrv::Response::SharedPtr response) {
        requests_.push_back(*request);
        response->success = true;
      });
    node_->Initialize();
    // The tree is ticked only with these two set.
    node_->GetLightsTreeBlackboard()->set<bool>("e_stop_state", false);
    node_->GetLightsTreeBlackboard()->set<unsigned>("battery_status", 0);
    protection_pub_ = node_->create_publisher<BatteryProtectionMsg>(
      "battery/protection", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    e_stop_pub_ = node_->create_publisher<std_msgs::msg::Bool>(
      "hardware/e_stop", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  }

  ~TestLightsManagerUVP() { std::filesystem::remove(bt_project_path_); }

  void SpinFor(const std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  // Publishes the state every second, as the battery driver does, while spinning.
  void PublishFor(const BatteryProtectionMsg & msg, const std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    auto next_publish = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() < end) {
      if (std::chrono::steady_clock::now() >= next_publish) {
        protection_pub_->publish(msg);
        next_publish += std::chrono::milliseconds(1000);
      }
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  void Publish(const std::uint8_t state, const bool reactions_enabled)
  {
    BatteryProtectionMsg msg;
    msg.state = state;
    msg.reactions_enabled = reactions_enabled;
    protection_pub_->publish(msg);
    SpinFor(std::chrono::milliseconds(500));
  }

  bool ChargeAsap() { return node_->GetLightsTreeBlackboard()->get<bool>("charge_asap"); }

  std::string bt_project_path_;
  std::shared_ptr<LightsManagerNodeWrapper> node_;
  rclcpp::Publisher<BatteryProtectionMsg>::SharedPtr protection_pub_;
  std::vector<SetLEDAnimationSrv::Request> requests_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr e_stop_pub_;
  rclcpp::Service<SetLEDAnimationSrv>::SharedPtr set_animation_server_;
};

TEST_F(TestLightsManagerUVP, ChargeAsapSetWithReactionsEnabled)
{
  EXPECT_EQ(1u, node_->count_subscribers("/battery/protection"));
  EXPECT_FALSE(ChargeAsap());
  Publish(BatteryProtectionMsg::STATE_CHARGE_ASAP, true);
  EXPECT_TRUE(ChargeAsap());
  Publish(BatteryProtectionMsg::STATE_UVP, true);
  EXPECT_TRUE(ChargeAsap());
}

TEST_F(TestLightsManagerUVP, ChargeAsapStaysOffWithReactionsDisabled)
{
  Publish(BatteryProtectionMsg::STATE_CHARGE_ASAP, false);
  EXPECT_FALSE(ChargeAsap());
}

TEST_F(TestLightsManagerUVP, ChargeAsapClearsWithTheProtection)
{
  Publish(BatteryProtectionMsg::STATE_CHARGE_ASAP, true);
  ASSERT_TRUE(ChargeAsap());
  Publish(BatteryProtectionMsg::STATE_OK, true);
  EXPECT_FALSE(ChargeAsap());
}

TEST_F(TestLightsManagerUVP, ChargeAsapClearsOnStaleData)
{
  Publish(BatteryProtectionMsg::STATE_CHARGE_ASAP, true);
  ASSERT_TRUE(ChargeAsap());
  SpinFor(std::chrono::milliseconds(3200));
  EXPECT_FALSE(ChargeAsap());
}

TEST_F(TestLightsManagerUVP, DriveWindowCountdown)
{
  BatteryProtectionMsg msg;
  msg.state = BatteryProtectionMsg::STATE_UVP;
  msg.mode = BatteryProtectionMsg::MODE_STOP;
  msg.reactions_enabled = true;
  node_->SetUvpDriveWindowS(30.0f);
  std_msgs::msg::Bool e_stop;

  e_stop.data = true;
  e_stop_pub_->publish(e_stop);
  PublishFor(msg, std::chrono::milliseconds(500));
  EXPECT_TRUE(requests_.empty());

  e_stop.data = false;
  e_stop_pub_->publish(e_stop);
  PublishFor(msg, std::chrono::milliseconds(500));
  ASSERT_EQ(1u, requests_.size());
  EXPECT_EQ(LEDAnimationMsg::UVP_DRIVE_WINDOW, requests_[0].animation.id);
  EXPECT_TRUE(requests_[0].repeating);
  float remaining = 0.0f;
  float total = 0.0f;
  ASSERT_EQ(2, std::sscanf(requests_[0].animation.param.c_str(), "%f %f", &remaining, &total));
  EXPECT_FLOAT_EQ(30.0f, total);
  EXPECT_GT(remaining, 29.0f);
  EXPECT_LE(remaining, 30.0f);

  e_stop.data = true;
  e_stop_pub_->publish(e_stop);
  PublishFor(msg, std::chrono::milliseconds(500));
  ASSERT_EQ(2u, requests_.size());
  EXPECT_EQ(LEDAnimationMsg::UVP_DRIVE_WINDOW, requests_[1].animation.id);
  EXPECT_EQ("0.00 30.00", requests_[1].animation.param);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
