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
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "yaml-cpp/yaml.h"

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

#include "husarion_ugv_lights/lights_controller_node.hpp"
#include "husarion_ugv_utils/test/ros_test_utils.hpp"
#include "husarion_ugv_utils/test/test_utils.hpp"

class ControllerNodeWrapper : public husarion_ugv_lights::LightsControllerNode
{
public:
  ControllerNodeWrapper(const rclcpp::NodeOptions & options) : LightsControllerNode(options) {}

  void InitializeLEDPanels(const YAML::Node & panels_description)
  {
    return LightsControllerNode::InitializeLEDPanels(panels_description);
  }

  void InitializeLEDSegments(const YAML::Node & segments_description, const float controller_freq)
  {
    return LightsControllerNode::InitializeLEDSegments(segments_description, controller_freq);
  }

  void LoadAnimation(const YAML::Node & animation_description)
  {
    return LightsControllerNode::LoadAnimation(animation_description);
  }

  void AddAnimationToQueue(
    const std::size_t animation_id, const bool repeating, const std::string & param = "")
  {
    return LightsControllerNode::AddAnimationToLayer(animation_id, repeating, param);
  }

  void UpdateAndPublishAnimation() { return LightsControllerNode::UpdateAndPublishAnimation(); }
};

class TestLightsControllerNode : public testing::Test
{
public:
  TestLightsControllerNode();
  ~TestLightsControllerNode();

protected:
  void CreateLEDConfig(
    const std::filesystem::path file_path, const std::size_t segment_channel = kTestChannel);
  void CreateNode(const std::vector<rclcpp::Parameter> & extra_params = {});

  static constexpr std::size_t kTestNumberOfLeds = 10;
  static constexpr std::size_t kTestChannel = 1;
  static constexpr char kTestSegmentName[] = "test";
  static constexpr char kTestSegmentLedRange[] = "0-9";

  std::filesystem::path animations_config_path_;
  std::shared_ptr<ControllerNodeWrapper> lights_controller_node_;
};

TestLightsControllerNode::TestLightsControllerNode()
{
  animations_config_path_ = testing::TempDir() + "/animations.yaml";

  CreateLEDConfig(animations_config_path_);
  CreateNode();
}

void TestLightsControllerNode::CreateNode(const std::vector<rclcpp::Parameter> & extra_params)
{
  std::vector<rclcpp::Parameter> params = extra_params;
  params.push_back(rclcpp::Parameter("animations_config_path", animations_config_path_));

  rclcpp::NodeOptions options;
  options.parameter_overrides(params);

  lights_controller_node_.reset();
  lights_controller_node_ = std::make_shared<ControllerNodeWrapper>(options);
}

TestLightsControllerNode::~TestLightsControllerNode()
{
  std::filesystem::remove(animations_config_path_);
}

void TestLightsControllerNode::CreateLEDConfig(
  const std::filesystem::path file_path, const std::size_t segment_channel)
{
  YAML::Node panel;
  panel["channel"] = kTestChannel;
  panel["number_of_leds"] = kTestNumberOfLeds;

  YAML::Node segment;
  segment["name"] = kTestSegmentName;
  segment["channel"] = segment_channel;
  segment["led_range"] = kTestSegmentLedRange;

  YAML::Node segments_map;
  segments_map["test"] = std::vector<std::string>(1, kTestSegmentName);

  YAML::Node animation;
  animation["image"] = "$(find husarion_ugv_lights)/test/files/strip01_red.png";
  animation["duration"] = 2;

  YAML::Node animation_desc;
  animation_desc["type"] = "husarion_ugv_lights::ImageAnimation";
  animation_desc["segments"] = "test";
  animation_desc["animation"] = animation;

  YAML::Node led_animation_0;
  led_animation_0["id"] = 0;
  led_animation_0["animations"] = std::vector<YAML::Node>(1, animation_desc);
  YAML::Node led_animation_1;
  led_animation_1["id"] = 1;
  led_animation_1["animations"] = std::vector<YAML::Node>(1, animation_desc);
  led_animation_1["priority"] = 2;

  std::vector<YAML::Node> led_animations;
  led_animations.push_back(led_animation_0);
  led_animations.push_back(led_animation_1);

  YAML::Node animations_config;
  animations_config["panels"] = std::vector<YAML::Node>(1, panel);
  animations_config["segments"] = std::vector<YAML::Node>(1, segment);
  animations_config["segments_map"] = segments_map;
  animations_config["led_animations"] = led_animations;

  YAML::Emitter out;
  out << animations_config;

  std::ofstream fout(file_path);
  if (fout.is_open()) {
    fout << out.c_str();
    fout.close();
  } else {
    throw std::runtime_error("Failed to create file: " + std::string(file_path));
  }
}

TEST_F(TestLightsControllerNode, InitializeLEDPanelsThrowRepeatingChannel)
{
  YAML::Node panel_1_desc;
  panel_1_desc["channel"] = kTestChannel;
  panel_1_desc["number_of_leds"] = kTestNumberOfLeds;

  YAML::Node panel_2_desc;
  panel_2_desc["channel"] = kTestChannel;
  panel_2_desc["number_of_leds"] = kTestNumberOfLeds;

  std::vector<YAML::Node> panels;
  panels.push_back(panel_1_desc);
  panels.push_back(panel_2_desc);

  YAML::Node panels_desc;
  panels_desc["panels"] = panels;

  EXPECT_TRUE(husarion_ugv_utils::test_utils::IsMessageThrown<std::runtime_error>(
    [&]() { lights_controller_node_->InitializeLEDPanels(panels_desc["panels"]); },
    "Multiple panels with channel nr"));
}

TEST_F(TestLightsControllerNode, InitializeLEDSegmentsThrowRepeatingName)
{
  YAML::Node segment_1_desc;
  segment_1_desc["name"] = kTestSegmentName;
  segment_1_desc["channel"] = kTestChannel;
  segment_1_desc["led_range"] = kTestSegmentLedRange;

  YAML::Node segment_2_desc;
  segment_2_desc["name"] = kTestSegmentName;
  segment_2_desc["channel"] = kTestChannel;
  segment_2_desc["led_range"] = kTestSegmentLedRange;

  std::vector<YAML::Node> segments;
  segments.push_back(segment_1_desc);
  segments.push_back(segment_2_desc);

  YAML::Node segments_desc;
  segments_desc["segments"] = segments;

  EXPECT_TRUE(husarion_ugv_utils::test_utils::IsMessageThrown<std::runtime_error>(
    [&]() { lights_controller_node_->InitializeLEDSegments(segments_desc["segments"], 50.0); },
    "Multiple segments with given name found"));
}

TEST_F(TestLightsControllerNode, LoadAnimationInvalidPriority)
{
  YAML::Node led_animation_desc;
  led_animation_desc["id"] = 11;
  led_animation_desc["priority"] = 40;

  EXPECT_TRUE(husarion_ugv_utils::test_utils::IsMessageThrown<std::runtime_error>(
    [&]() { lights_controller_node_->LoadAnimation(led_animation_desc); },
    "Invalid LED animation priority"));

  led_animation_desc["priority"] = 4;

  EXPECT_TRUE(husarion_ugv_utils::test_utils::IsMessageThrown<std::runtime_error>(
    [&]() { lights_controller_node_->LoadAnimation(led_animation_desc); },
    "Invalid LED animation priority"));
}

TEST_F(TestLightsControllerNode, LoadAnimationThrowRepeatingID)
{
  YAML::Node led_animation_desc;
  led_animation_desc["id"] = 11;
  led_animation_desc["animations"] = std::vector<YAML::Node>();

  ASSERT_NO_THROW(lights_controller_node_->LoadAnimation(led_animation_desc));

  EXPECT_TRUE(husarion_ugv_utils::test_utils::IsMessageThrown<std::runtime_error>(
    [&]() { lights_controller_node_->LoadAnimation(led_animation_desc); },
    "Animation with given ID already exists"));
}

TEST_F(TestLightsControllerNode, UpdateAndPublishAnimationSurvivesNonRuntimeError)
{
  // A segment on a channel without a panel makes the converter's panels.at() throw out_of_range.
  CreateLEDConfig(animations_config_path_, kTestChannel + 1);
  CreateNode();

  YAML::Node animation;
  animation["image"] = "$(find husarion_ugv_lights)/test/files/animation.png";
  animation["duration"] = 2;
  YAML::Node animation_desc;
  animation_desc["type"] = "husarion_ugv_lights::ImageAnimation";
  animation_desc["segments"] = "test";
  animation_desc["animation"] = animation;
  YAML::Node led_animation;
  led_animation["id"] = 2;
  led_animation["animations"] = std::vector<YAML::Node>(1, animation_desc);
  lights_controller_node_->LoadAnimation(led_animation);
  lights_controller_node_->AddAnimationToQueue(2, false);

  EXPECT_NO_THROW(lights_controller_node_->UpdateAndPublishAnimation());
}

TEST_F(TestLightsControllerNode, AddAnimationToQueueThrowBadAnimationID)
{
  EXPECT_TRUE(husarion_ugv_utils::test_utils::IsMessageThrown<std::runtime_error>(
    [&]() { lights_controller_node_->AddAnimationToQueue(99, false); }, "No animation with ID:"));
}

class FrameListener
{
public:
  explicit FrameListener(const rclcpp::Node::SharedPtr & publisher_node)
  : node_(std::make_shared<rclcpp::Node>("frame_listener"))
  {
    sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
      "lights/channel_1_frame", 10,
      [this](const sensor_msgs::msg::Image::SharedPtr msg) { frames.push_back(*msg); });

    // Wait for discovery, so the first frame is not lost.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (publisher_node->count_subscribers("lights/channel_1_frame") == 0 &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  // Spins until the expected number of frames arrived, or a timeout.
  void SpinUntil(
    const std::size_t expected,
    const std::chrono::milliseconds timeout = std::chrono::milliseconds(2000))
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (frames.size() < expected && std::chrono::steady_clock::now() < deadline) {
      husarion_ugv_utils::test_utils::SpinSome(node_);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  std::vector<sensor_msgs::msg::Image> frames;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};

TEST_F(TestLightsControllerNode, UnchangedFramePublishedEveryTickByDefault)
{
  FrameListener listener(lights_controller_node_);

  for (int i = 0; i < 5; ++i) {
    lights_controller_node_->UpdateAndPublishAnimation();
  }
  listener.SpinUntil(5);
  EXPECT_EQ(5u, listener.frames.size());
}

TEST_F(TestLightsControllerNode, UnchangedFrameRepeatedOnlyAtKeepalivePeriod)
{
  // Long enough that the ticks below land inside one period on a loaded machine.
  constexpr double keepalive_period = 1.5;
  CreateNode({rclcpp::Parameter("frame_keepalive_period", keepalive_period)});
  FrameListener listener(lights_controller_node_);

  // No segment has an animation, so every tick renders the same frame.
  for (int i = 0; i < 5; ++i) {
    lights_controller_node_->UpdateAndPublishAnimation();
  }
  // Waits briefly for a second frame that must not come.
  listener.SpinUntil(1);
  listener.SpinUntil(2, std::chrono::milliseconds(200));
  ASSERT_EQ(1u, listener.frames.size());

  std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(keepalive_period * 1000)));
  lights_controller_node_->UpdateAndPublishAnimation();
  lights_controller_node_->UpdateAndPublishAnimation();
  listener.SpinUntil(2);
  listener.SpinUntil(3, std::chrono::milliseconds(200));
  ASSERT_EQ(2u, listener.frames.size());
  EXPECT_EQ(listener.frames[0].data, listener.frames[1].data);

  YAML::Node animation;
  animation["image"] = "$(find husarion_ugv_lights)/test/files/animation.png";
  animation["duration"] = 2;
  YAML::Node animation_desc;
  animation_desc["type"] = "husarion_ugv_lights::ImageAnimation";
  animation_desc["segments"] = "test";
  animation_desc["animation"] = animation;
  YAML::Node led_animation;
  led_animation["id"] = 2;
  led_animation["animations"] = std::vector<YAML::Node>(1, animation_desc);
  lights_controller_node_->LoadAnimation(led_animation);

  // A changed frame goes out at once.
  lights_controller_node_->AddAnimationToQueue(2, false);
  lights_controller_node_->UpdateAndPublishAnimation();
  listener.SpinUntil(3);
  ASSERT_EQ(3u, listener.frames.size());
  EXPECT_NE(listener.frames[1].data, listener.frames[2].data);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);

  auto result = RUN_ALL_TESTS();

  rclcpp::shutdown();
  return result;
}
