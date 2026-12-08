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

#include <any>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "gtest/gtest.h"

#include "behaviortree_cpp/tree_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "husarion_ugv_manager/behavior_tree_utils.hpp"
#include "husarion_ugv_utils/test/test_utils.hpp"

class TestRegisterBT : public testing::Test
{
public:
  TestRegisterBT();
  ~TestRegisterBT();

protected:
  void CreateBTProjectFile(const std::string & tree_xml);

  std::string bt_project_path_;

private:
  const std::string simple_tree_ = R"(
    <root BTCPP_format="4" project_name="Test">
      <BehaviorTree ID="TestTree">
        <Sequence>
          <AlwaysSuccess/>
        </Sequence>
      </BehaviorTree>
    </root>
  )";
};

TestRegisterBT::TestRegisterBT()
{
  bt_project_path_ = testing::TempDir() + "test_bt.btproj";
  CreateBTProjectFile(simple_tree_);
}

TestRegisterBT::~TestRegisterBT() { std::filesystem::remove(bt_project_path_); }

void TestRegisterBT::CreateBTProjectFile(const std::string & tree_xml)
{
  std::ofstream out(bt_project_path_);
  if (out.is_open()) {
    out << tree_xml;
    out.close();
  }
}

TEST_F(TestRegisterBT, RegisterBehaviorTreeInvalidPlugin)
{
  BT::BehaviorTreeFactory factory;

  EXPECT_THROW(
    husarion_ugv_manager::behavior_tree_utils::RegisterBehaviorTree(
      factory, bt_project_path_, {"invalid_bt_node"}),
    BT::RuntimeError);
}

TEST_F(TestRegisterBT, RegisterBehaviorTree)
{
  BT::BehaviorTreeFactory factory;

  EXPECT_NO_THROW(husarion_ugv_manager::behavior_tree_utils::RegisterBehaviorTree(
    factory, bt_project_path_, {"tick_after_timeout_bt_node", "signal_shutdown_bt_node"}));

  // check if nodes were registered
  auto nodes = factory.manifests();
  EXPECT_TRUE(nodes.find("TickAfterTimeout") != nodes.end());
  EXPECT_TRUE(nodes.find("SignalShutdown") != nodes.end());

  // check if tree was registered
  auto trees = factory.registeredBehaviorTrees();
  EXPECT_TRUE(std::find(trees.begin(), trees.end(), "TestTree") != trees.end());
}

TEST_F(TestRegisterBT, RegisterBehaviorTreeROS)
{
  BT::BehaviorTreeFactory factory;

  rclcpp::init(0, nullptr);

  BT::RosNodeParams params;
  params.nh = std::make_shared<rclcpp::Node>("test_node");

  EXPECT_NO_THROW(husarion_ugv_manager::behavior_tree_utils::RegisterBehaviorTree(
    factory, bt_project_path_, {}, params,
    {"call_trigger_service_bt_node", "call_set_bool_service_bt_node"}));

  // check if nodes were registered
  auto nodes = factory.manifests();
  EXPECT_TRUE(nodes.find("CallTriggerService") != nodes.end());
  EXPECT_TRUE(nodes.find("CallSetBoolService") != nodes.end());

  // check if tree was registered
  auto trees = factory.registeredBehaviorTrees();
  EXPECT_TRUE(std::find(trees.begin(), trees.end(), "TestTree") != trees.end());

  rclcpp::shutdown();
}

TEST(TestCreateRosNodeParamsFromBlackboard, EmptyBlackboard)
{
  BT::NodeConfiguration config;
  EXPECT_TRUE(husarion_ugv_utils::test_utils::IsMessageThrown<std::runtime_error>(
    [&]() { husarion_ugv_manager::behavior_tree_utils::CreateRosNodeParamsFromBlackboard(config); },
    "Blackboard is nullptr"));
}

TEST(TestCreateRosNodeParamsFromBlackboard, MissingKeyNode)
{
  BT::NodeConfiguration config;
  config.blackboard = BT::Blackboard::create();

  EXPECT_TRUE(husarion_ugv_utils::test_utils::IsMessageThrown<BT::RuntimeError>(
    [&]() { husarion_ugv_manager::behavior_tree_utils::CreateRosNodeParamsFromBlackboard(config); },
    "Failed to get rclcpp::Node"));
}

TEST(TestCreateRosNodeParamsFromBlackboard, NodeNullPtr)
{
  BT::NodeConfiguration config;
  config.blackboard = BT::Blackboard::create();
  config.blackboard->set("node", rclcpp::Node::SharedPtr());

  EXPECT_TRUE(husarion_ugv_utils::test_utils::IsMessageThrown<BT::RuntimeError>(
    [&]() { husarion_ugv_manager::behavior_tree_utils::CreateRosNodeParamsFromBlackboard(config); },
    "rclcpp::Node is nullptr"));
}

TEST(TestCreateRosNodeParamsFromBlackboard, GoodInput)
{
  rclcpp::init(0, nullptr);
  BT::NodeConfiguration config;
  config.blackboard = BT::Blackboard::create();
  auto node = std::make_shared<rclcpp::Node>("test_node");
  config.blackboard->set("node", node);

  auto params =
    husarion_ugv_manager::behavior_tree_utils::CreateRosNodeParamsFromBlackboard(config);

  EXPECT_FALSE(params.nh.expired());

  rclcpp::shutdown();
}

TEST(TestConvertFromStringPoseStamped, GoodInput)
{
  constexpr double time_threshold = 0.1;
  constexpr float epsilon = 1e-3;

  auto str = "1;2;3;0.1;0.2;0.1;pose";
  auto result = BT::convertFromString<geometry_msgs::msg::PoseStamped>(str);

  auto time_diff = rclcpp::Clock().now() - rclcpp::Time(result.header.stamp, RCL_SYSTEM_TIME);
  EXPECT_LE(time_diff.seconds(), time_threshold);
  EXPECT_EQ(result.header.frame_id, "pose");

  EXPECT_NEAR(result.pose.position.x, 1, epsilon);
  EXPECT_NEAR(result.pose.position.y, 2, epsilon);
  EXPECT_NEAR(result.pose.position.z, 3, epsilon);

  EXPECT_NEAR(result.pose.orientation.x, 0.0447, epsilon);
  EXPECT_NEAR(result.pose.orientation.y, 0.1021, epsilon);
  EXPECT_NEAR(result.pose.orientation.z, 0.0447, epsilon);
  EXPECT_NEAR(result.pose.orientation.w, 0.9928, epsilon);
}

TEST(TestConvertFromStringPoseStamped, WrongInput)
{
  auto str = "";
  EXPECT_THROW(BT::convertFromString<geometry_msgs::msg::PoseStamped>(str), BT::RuntimeError);
  str = "1;2;3;0.1;0.2;0.1;";
  EXPECT_THROW(BT::convertFromString<geometry_msgs::msg::PoseStamped>(str), BT::RuntimeError);
  str = "1;2;3;0.1;0.2;0.1;pose;0.1";
  EXPECT_THROW(BT::convertFromString<geometry_msgs::msg::PoseStamped>(str), BT::RuntimeError);
  str = "pose;1;2;3;0.1;0.2;0.1;";
  EXPECT_THROW(BT::convertFromString<geometry_msgs::msg::PoseStamped>(str), BT::RuntimeError);
}

TEST(TestConvertFromStringVectorOfDouble, GoodInput)
{
  constexpr float epsilon = 1e-6;

  auto str = "1;2;3;0.1;0.2;0.1";
  auto result = BT::convertFromString<std::vector<float>>(str);

  EXPECT_NEAR(result[0], 1, epsilon);
  EXPECT_NEAR(result[1], 2, epsilon);
  EXPECT_NEAR(result[2], 3, epsilon);
  EXPECT_NEAR(result[3], 0.1, epsilon);
  EXPECT_NEAR(result[4], 0.2, epsilon);
  EXPECT_NEAR(result[5], 0.1, epsilon);
}

TEST(TestConvertFromStringVectorOfFloat, WrongInput)
{
  auto str = "1;2;3;0.1;a;0.2";
  EXPECT_THROW(BT::convertFromString<std::vector<float>>(str), BT::RuntimeError);
}

using TriggerSrv = std_srvs::srv::Trigger;

void TriggerCB(const TriggerSrv::Request::SharedPtr, TriggerSrv::Response::SharedPtr) {}

TEST(TestWaitForServices, ServiceAvailable)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto service = node->create_service<TriggerSrv>("test_service", TriggerCB);

  EXPECT_TRUE(husarion_ugv_manager::behavior_tree_utils::WaitForServices(
    node, {"test_service"}, std::chrono::milliseconds(1000)));

  rclcpp::shutdown();
}

TEST(TestWaitForServices, ServiceUnavailable)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_node");
  // Only one of the two services has a server, and a client alone does not count.
  auto service = node->create_service<TriggerSrv>("test_service", TriggerCB);
  auto client = node->create_client<TriggerSrv>("other_service");

  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(husarion_ugv_manager::behavior_tree_utils::WaitForServices(
    node, {"test_service", "other_service"}, std::chrono::milliseconds(200)));
  EXPECT_GE(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(200));

  rclcpp::shutdown();
}

TEST(TestWaitForServices, ServiceStartsLater)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto server_node = std::make_shared<rclcpp::Node>("server_node");
  rclcpp::Service<TriggerSrv>::SharedPtr service;

  // Later than ros_communication_timeout.availability, the wait of each service node of the tree
  std::thread server_thread([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    service = server_node->create_service<TriggerSrv>("test_service", TriggerCB);
  });

  EXPECT_TRUE(husarion_ugv_manager::behavior_tree_utils::WaitForServices(
    node, {"test_service"}, std::chrono::milliseconds(5000)));

  server_thread.join();
  rclcpp::shutdown();
}

namespace
{
bool ReadsChargeAsap(const std::string & body)
{
  BT::BehaviorTreeFactory factory;
  const auto tree = factory.createTreeFromText(
    "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Main\">" + body + "</BehaviorTree></root>");
  return husarion_ugv_manager::behavior_tree_utils::TreeReadsEntry(tree, "charge_asap");
}
}  // namespace

TEST(TestTreeReadsEntry, FindsTheEntryInConditionsAndPorts)
{
  EXPECT_TRUE(ReadsChargeAsap("<AlwaysSuccess _skipIf=\"charge_asap\"/>"));
  EXPECT_TRUE(ReadsChargeAsap("<AlwaysSuccess _skipIf=\"a &gt; b || !charge_asap\"/>"));
  EXPECT_TRUE(ReadsChargeAsap("<AlwaysSuccess _onSuccess=\"x := charge_asap\"/>"));
  EXPECT_TRUE(ReadsChargeAsap("<Script code=\"x := charge_asap\"/>"));
}

TEST(TestTreeReadsEntry, IgnoresOtherEntries)
{
  EXPECT_FALSE(ReadsChargeAsap("<AlwaysSuccess/>"));
  EXPECT_FALSE(ReadsChargeAsap("<AlwaysSuccess _skipIf=\"charge_asap_old\"/>"));
  EXPECT_FALSE(ReadsChargeAsap("<AlwaysSuccess _skipIf=\"no_charge_asap\"/>"));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);

  auto run_tests = RUN_ALL_TESTS();

  return run_tests;
}
