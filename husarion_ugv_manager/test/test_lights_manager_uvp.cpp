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
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "rclcpp/rclcpp.hpp"

#include "husarion_ugv_msgs/msg/battery_protection.hpp"

#include <husarion_ugv_manager/lights_manager_node.hpp>

using BatteryProtectionMsg = husarion_ugv_msgs::msg::BatteryProtection;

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
    node_->Initialize();
    // The tree is ticked only with these two set.
    node_->GetLightsTreeBlackboard()->set<bool>("e_stop_state", false);
    node_->GetLightsTreeBlackboard()->set<unsigned>("battery_status", 0);
    protection_pub_ = node_->create_publisher<BatteryProtectionMsg>(
      "battery/protection", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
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

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
