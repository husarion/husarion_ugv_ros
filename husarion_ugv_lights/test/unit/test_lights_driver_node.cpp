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
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "husarion_ugv_msgs/msg/led_output_state.hpp"
#include "husarion_ugv_msgs/srv/set_led_brightness.hpp"

#include "husarion_ugv_lights/apa102.hpp"
#include "husarion_ugv_lights/lights_driver_node.hpp"
#include "husarion_ugv_utils/test/ros_test_utils.hpp"
#include "husarion_ugv_utils/test/test_utils.hpp"

using ImageMsg = sensor_msgs::msg::Image;
using SetBoolSrv = std_srvs::srv::SetBool;
using SetLEDBrightnessSrv = husarion_ugv_msgs::srv::SetLEDBrightness;
using LEDOutputStateMsg = husarion_ugv_msgs::msg::LEDOutputState;

class MockAPA102 : public husarion_ugv_lights::APA102Interface
{
public:
  MOCK_METHOD(void, SetGlobalBrightness, (const std::uint8_t brightness), (override));
  MOCK_METHOD(void, SetGlobalBrightness, (const float brightness), (override));
  MOCK_METHOD(void, SetPanel, (const std::vector<std::uint8_t> & frame), (const, override));
  MOCK_METHOD(void, SetSPISpeed, (const std::uint32_t speed), (override));

  using NiceMock = testing::NiceMock<MockAPA102>;
};

class DriverNodeWrapper : public husarion_ugv_lights::LightsDriverNode
{
public:
  DriverNodeWrapper(
    std::shared_ptr<MockAPA102> channel_1, std::shared_ptr<MockAPA102> channel_2,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions().use_intra_process_comms(true))
  : LightsDriverNode(channel_1, channel_2, options)
  {
    // The tests call InitializationTimerCB themselves.
    initialization_timer_->cancel();
  }

  void ClearLEDs() { return LightsDriverNode::ClearLEDs(); }

  void InitializationTimerCB() { return LightsDriverNode::InitializationTimerCB(); }

  void EnableLEDOutputCB(
    const SetBoolSrv::Request::SharedPtr & req, SetBoolSrv::Response::SharedPtr res)
  {
    return LightsDriverNode::EnableLEDOutputCB(req, res);
  }

  diagnostic_msgs::msg::DiagnosticStatus DiagnoseLights()
  {
    diagnostic_updater::DiagnosticStatusWrapper status;
    LightsDriverNode::DiagnoseLights(status);
    return status;
  }

  void SetBrightnessCB(
    const SetLEDBrightnessSrv::Request::SharedPtr & req,
    SetLEDBrightnessSrv::Response::SharedPtr res)
  {
    return LightsDriverNode::SetBrightnessCB(req, res);
  }

  void ToggleLEDControlCB(rclcpp::Client<SetBoolSrv>::SharedFutureWithRequest future)
  {
    return LightsDriverNode::ToggleLEDControlCB(future);
  }

  void FrameCB(
    const ImageMsg::UniquePtr & msg, const husarion_ugv_lights::APA102Interface::SharedPtr & panel,
    const rclcpp::Time & last_time, const std::string & panel_name)
  {
    auto last_time_copy = last_time;
    return LightsDriverNode::FrameCB(msg, panel, last_time_copy, panel_name);
  }

  // Same call as the channel_1 subscription, with the reference stamp kept by the node.
  void Channel1FrameCB(
    const ImageMsg::UniquePtr & msg, const husarion_ugv_lights::APA102Interface::SharedPtr & panel)
  {
    LightsDriverNode::FrameCB(msg, panel, channel_1_ts_, "channel_1");
  }

  int GetNumLed(const std::string & panel_name) const
  {
    return panel_name == "channel_1" ? channel_1_num_led_ : channel_2_num_led_;
  }
  double GetTimeout() const { return frame_timeout_; }
  bool GetLedControlGranted() const { return led_control_granted_; }
  bool GetLedControlPending() const { return led_control_pending_; }
  unsigned GetInitializationAttempt() const { return initialization_attempt_; }
  std::size_t PruneLEDControlRequests()
  {
    return enable_led_control_client_->prune_pending_requests();
  }
  void BackdateLedControlCall(const std::chrono::seconds age)
  {
    led_control_call_time_ = this->now() - rclcpp::Duration(age);
  }

  rclcpp::Time SetChannel1Ts(const rclcpp::Time & ts) { return channel_1_ts_ = ts; }
  rclcpp::Time SetChannel2Ts(const rclcpp::Time & ts) { return channel_2_ts_ = ts; }
};

// A namespace of its own, so the LED control service of another test running in parallel on the
// same ROS domain is not seen here.
std::string UniqueNamespace(const std::string & name)
{
  return "/" + name + "_" + std::to_string(getpid());
}

rclcpp::NodeOptions IsolatedOptions(const std::string & name)
{
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  options.arguments({"--ros-args", "-r", "__ns:=" + UniqueNamespace(name)});
  return options;
}

class TestLightsDriverNode : public testing::Test
{
protected:
  TestLightsDriverNode();
  ~TestLightsDriverNode() {};

  ImageMsg::UniquePtr CreateValidImageMsg(const std::string & panel_name);
  std::shared_future<std::pair<SetBoolSrv::Request::SharedPtr, SetBoolSrv::Response::SharedPtr>>
  CreateSetBoolSrvFuture(bool request_data, bool response_success);

  std::shared_ptr<MockAPA102> channel_1_;
  std::shared_ptr<MockAPA102> channel_2_;
  std::unique_ptr<DriverNodeWrapper> lights_driver_node_;
};

TestLightsDriverNode::TestLightsDriverNode()
{
  channel_1_ = std::make_shared<MockAPA102::NiceMock>();
  channel_2_ = std::make_shared<MockAPA102::NiceMock>();

  lights_driver_node_ = std::make_unique<DriverNodeWrapper>(channel_1_, channel_2_);
}

ImageMsg::UniquePtr TestLightsDriverNode::CreateValidImageMsg(const std::string & panel_name)
{
  ImageMsg::UniquePtr msg(new ImageMsg);

  // Filling the message with valid data
  msg->header.stamp = lights_driver_node_->now();
  msg->header.frame_id = "image_frame";
  msg->height = 1;
  msg->width = lights_driver_node_->GetNumLed(panel_name);
  msg->encoding = sensor_msgs::image_encodings::RGBA8;
  msg->is_bigendian = false;
  msg->step = msg->width * 4;
  msg->data = std::vector<uint8_t>(msg->step * msg->height, 255);

  return msg;
}

std::shared_future<std::pair<SetBoolSrv::Request::SharedPtr, SetBoolSrv::Response::SharedPtr>>
TestLightsDriverNode::CreateSetBoolSrvFuture(bool request_data, bool response_success)
{
  auto request = std::make_shared<SetBoolSrv::Request>();
  request->data = request_data;

  auto response = std::make_shared<SetBoolSrv::Response>();
  response->success = response_success;

  std::promise<std::pair<SetBoolSrv::Request::SharedPtr, SetBoolSrv::Response::SharedPtr>> promise;
  promise.set_value(std::make_pair(request, response));

  return promise.get_future();
}

TEST_F(TestLightsDriverNode, TestInitialization)
{
  auto channel_1 = std::make_shared<MockAPA102>();
  auto channel_2 = std::make_shared<MockAPA102>();
  auto lights_driver_node = std::make_shared<DriverNodeWrapper>(channel_1, channel_2);

  EXPECT_TRUE(lights_driver_node != nullptr);
  EXPECT_TRUE(lights_driver_node->get_parameter("led_control_retry_forever").as_bool());
}

TEST_F(TestLightsDriverNode, ConstructorAdvertisesOutputControl)
{
  auto listener = std::make_shared<rclcpp::Node>("output_control_listener");
  LEDOutputStateMsg::SharedPtr state;
  auto sub = listener->create_subscription<LEDOutputStateMsg>(
    "lights/output_state", rclcpp::QoS(1).transient_local(),
    [&state](const LEDOutputStateMsg::SharedPtr msg) { state = msg; });
  auto client = listener->create_client<SetBoolSrv>("lights/enable");

  // Latched by the constructor, before any service call.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!state && std::chrono::steady_clock::now() < deadline) {
    husarion_ugv_utils::test_utils::SpinSome(listener);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(state);
  EXPECT_TRUE(state->enabled);
  EXPECT_FALSE(state->control_granted);
  EXPECT_FLOAT_EQ(1.0f, state->brightness);
  EXPECT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
}

TEST_F(TestLightsDriverNode, ClearLEDs)
{
  auto num_led_1 = lights_driver_node_->GetNumLed("channel_1");
  auto num_led_2 = lights_driver_node_->GetNumLed("channel_2");
  std::vector<std::uint8_t> zero_frame_1(num_led_1 * 4, 0);
  std::vector<std::uint8_t> zero_frame_2(num_led_2 * 4, 0);

  EXPECT_CALL(*channel_1_, SetPanel(zero_frame_1)).Times(1);
  EXPECT_CALL(*channel_2_, SetPanel(zero_frame_2)).Times(1);

  lights_driver_node_->ClearLEDs();
}

// ### ToggleLEDControlCB tests ###

TEST_F(TestLightsDriverNode, ToggleLEDControlCBFailure)
{
  auto future = CreateSetBoolSrvFuture(true, false);

  lights_driver_node_->ToggleLEDControlCB(std::move(future));

  EXPECT_FALSE(lights_driver_node_->GetLedControlPending());
  EXPECT_FALSE(lights_driver_node_->GetLedControlGranted());
}

TEST_F(TestLightsDriverNode, ToggleLEDControlCBEnabled)
{
  auto future = CreateSetBoolSrvFuture(true, true);

  lights_driver_node_->ToggleLEDControlCB(std::move(future));

  EXPECT_FALSE(lights_driver_node_->GetLedControlPending());
  EXPECT_TRUE(lights_driver_node_->GetLedControlGranted());
}

TEST_F(TestLightsDriverNode, ToggleLEDControlCBDisabled)
{
  auto future = CreateSetBoolSrvFuture(false, true);

  lights_driver_node_->ToggleLEDControlCB(std::move(future));

  EXPECT_FALSE(lights_driver_node_->GetLedControlPending());
  EXPECT_FALSE(lights_driver_node_->GetLedControlGranted());
}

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

// ### FrameCB tests ###

TEST_F(TestLightsDriverNode, FrameCBSuccessNoControl)
{
  auto msg = CreateValidImageMsg("channel_1");

  EXPECT_CALL(*channel_1_, SetPanel(testing::_)).Times(0);

  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");
}

TEST_F(TestLightsDriverNode, FrameCBSuccess)
{
  auto msg_1 = CreateValidImageMsg("channel_1");
  auto msg_2 = CreateValidImageMsg("channel_2");

  auto future = CreateSetBoolSrvFuture(true, true);
  lights_driver_node_->ToggleLEDControlCB(std::move(future));

  EXPECT_CALL(*channel_1_, SetPanel(testing::_)).Times(1);
  EXPECT_CALL(*channel_2_, SetPanel(testing::_)).Times(1);

  lights_driver_node_->FrameCB(msg_1, channel_1_, msg_1->header.stamp, "channel_1");
  lights_driver_node_->FrameCB(msg_2, channel_2_, msg_2->header.stamp, "channel_2");
}

TEST_F(TestLightsDriverNode, FrameCBTimeout)
{
  auto msg = CreateValidImageMsg("channel_1");
  auto timeout = lights_driver_node_->GetTimeout();

  // Set timestamp to exceed timeout
  msg->header.stamp.sec = msg->header.stamp.sec - timeout - 1;

  auto future = CreateSetBoolSrvFuture(true, true);
  lights_driver_node_->ToggleLEDControlCB(std::move(future));

  EXPECT_CALL(*channel_1_, SetPanel(std::vector<std::uint8_t>(msg->data))).Times(0);

  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");
}

TEST_F(TestLightsDriverNode, FrameCBPast)
{
  auto msg = CreateValidImageMsg("channel_1");

  // Set last_time to be younger than msg timestamp
  auto future = CreateSetBoolSrvFuture(true, true);
  lights_driver_node_->ToggleLEDControlCB(std::move(future));

  EXPECT_CALL(*channel_1_, SetPanel(std::vector<std::uint8_t>(msg->data))).Times(0);

  lights_driver_node_->FrameCB(msg, channel_1_, lights_driver_node_->now(), "channel_1");
}

TEST_F(TestLightsDriverNode, FrameCBFuture)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
  lights_driver_node_->SetChannel1Ts(lights_driver_node_->now());

  auto future_msg = CreateValidImageMsg("channel_1");
  future_msg->header.stamp.sec += 10;
  future_msg->data.assign(future_msg->data.size(), 1);
  EXPECT_CALL(*channel_1_, SetPanel(std::vector<std::uint8_t>(future_msg->data))).Times(0);
  lights_driver_node_->Channel1FrameCB(future_msg, channel_1_);

  // The rejected frame must not move the reference stamp, or this one would be "from past".
  auto msg = CreateValidImageMsg("channel_1");
  EXPECT_CALL(*channel_1_, SetPanel(std::vector<std::uint8_t>(msg->data))).Times(1);
  lights_driver_node_->Channel1FrameCB(msg, channel_1_);

  const auto status = lights_driver_node_->DiagnoseLights();
  EXPECT_EQ("frame stamped in the future", GetDiagnosticValue(status, "Last drop reason"));
}

TEST_F(TestLightsDriverNode, DroppedFrameDoesNotMoveReferenceStamp)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
  lights_driver_node_->SetChannel1Ts(lights_driver_node_->now());

  auto dropped_msg = CreateValidImageMsg("channel_1");
  rclcpp::Time stamp(dropped_msg->header.stamp);
  dropped_msg->header.stamp =
    stamp + rclcpp::Duration::from_seconds(lights_driver_node_->GetTimeout() / 2.0);
  dropped_msg->width += 1;
  lights_driver_node_->Channel1FrameCB(dropped_msg, channel_1_);

  auto msg = CreateValidImageMsg("channel_1");
  EXPECT_CALL(*channel_1_, SetPanel(std::vector<std::uint8_t>(msg->data))).Times(1);
  lights_driver_node_->Channel1FrameCB(msg, channel_1_);
}

TEST_F(TestLightsDriverNode, FrameCBAcceptsFrameAfterClockStepBack)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
  // The last accepted frame was stamped before the clock stepped back by 10 s.
  lights_driver_node_->SetChannel1Ts(lights_driver_node_->now() + rclcpp::Duration(10, 0));

  auto msg = CreateValidImageMsg("channel_1");
  EXPECT_CALL(*channel_1_, SetPanel(std::vector<std::uint8_t>(msg->data))).Times(1);
  lights_driver_node_->Channel1FrameCB(msg, channel_1_);
}

TEST_F(TestLightsDriverNode, FrameCBEncoding)
{
  auto msg = CreateValidImageMsg("channel_1");

  // Set incorrect encoding
  msg->encoding = sensor_msgs::image_encodings::RGB8;

  auto future = CreateSetBoolSrvFuture(true, true);
  lights_driver_node_->ToggleLEDControlCB(std::move(future));

  EXPECT_CALL(*channel_1_, SetPanel(std::vector<std::uint8_t>(msg->data))).Times(0);

  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");
}

TEST_F(TestLightsDriverNode, FrameCBHeight)
{
  auto msg = CreateValidImageMsg("channel_1");

  // Set incorrect height
  msg->height = 2;

  auto future = CreateSetBoolSrvFuture(true, true);
  lights_driver_node_->ToggleLEDControlCB(std::move(future));

  EXPECT_CALL(*channel_1_, SetPanel(std::vector<std::uint8_t>(msg->data))).Times(0);

  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");
}

TEST_F(TestLightsDriverNode, FrameCBWidth)
{
  auto msg = CreateValidImageMsg("channel_1");

  // Set incorrect width
  msg->width = lights_driver_node_->GetNumLed("channel_1") + 1;

  auto future = CreateSetBoolSrvFuture(true, true);
  lights_driver_node_->ToggleLEDControlCB(std::move(future));

  EXPECT_CALL(*channel_1_, SetPanel(std::vector<std::uint8_t>(msg->data))).Times(0);

  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");
}

bool CallEnableLEDOutput(DriverNodeWrapper & node, const bool enable)
{
  auto req = std::make_shared<SetBoolSrv::Request>();
  auto res = std::make_shared<SetBoolSrv::Response>();
  req->data = enable;
  node.EnableLEDOutputCB(req, res);
  return res->success;
}

TEST_F(TestLightsDriverNode, EnableLEDOutputCBPublishesState)
{
  auto listener = std::make_shared<rclcpp::Node>("output_state_listener");
  LEDOutputStateMsg::SharedPtr last_state;
  auto sub = listener->create_subscription<LEDOutputStateMsg>(
    "lights/output_state", rclcpp::QoS(1).transient_local(),
    [&last_state](const LEDOutputStateMsg::SharedPtr msg) { last_state = msg; });

  auto wait_for_state = [&](bool enabled) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline) {
      husarion_ugv_utils::test_utils::SpinSome(listener);
      if (last_state && last_state->enabled == enabled) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  };

  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, false));
  ASSERT_TRUE(wait_for_state(false));
  EXPECT_FALSE(last_state->control_granted);
  EXPECT_FLOAT_EQ(1.0f, last_state->brightness);

  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, true));
  EXPECT_TRUE(wait_for_state(true));
}

TEST_F(TestLightsDriverNode, DisableClearsOnceWhenGranted)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));

  std::vector<std::uint8_t> zero_frame(lights_driver_node_->GetNumLed("channel_1") * 4, 0);
  EXPECT_CALL(*channel_1_, SetPanel(zero_frame)).Times(1);
  EXPECT_CALL(*channel_2_, SetPanel(zero_frame)).Times(1);

  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, false));
  // Already disabled, nothing is written again.
  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, false));
}

TEST_F(TestLightsDriverNode, DisableWithoutControlWritesNothing)
{
  EXPECT_CALL(*channel_1_, SetPanel(testing::_)).Times(0);
  EXPECT_CALL(*channel_2_, SetPanel(testing::_)).Times(0);

  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, false));
  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, true));
}

TEST_F(TestLightsDriverNode, FrameCBCachesWhileDisabled)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, false));

  auto msg = CreateValidImageMsg("channel_1");
  const std::vector<std::uint8_t> frame = msg->data;

  // Nothing reaches the strip while the output is off.
  EXPECT_CALL(*channel_1_, SetPanel(testing::_)).Times(0);
  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");
  testing::Mock::VerifyAndClearExpectations(channel_1_.get());

  // Turning it on writes the frame that arrived while it was off. Channel 2 never got one.
  EXPECT_CALL(*channel_1_, SetPanel(frame)).Times(1);
  EXPECT_CALL(*channel_2_, SetPanel(testing::_)).Times(0);
  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, true));
}

TEST_F(TestLightsDriverNode, FrameBeforeGrantWrittenOnGrant)
{
  auto msg = CreateValidImageMsg("channel_1");
  const std::vector<std::uint8_t> frame = msg->data;

  EXPECT_CALL(*channel_1_, SetPanel(testing::_)).Times(0);
  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");
  testing::Mock::VerifyAndClearExpectations(channel_1_.get());

  // The grant clears the strips, then shows the frame that arrived before it.
  std::vector<std::uint8_t> zero_frame(lights_driver_node_->GetNumLed("channel_1") * 4, 0);
  {
    testing::InSequence sequence;
    EXPECT_CALL(*channel_1_, SetPanel(zero_frame)).Times(1);
    EXPECT_CALL(*channel_1_, SetPanel(frame)).Times(1);
  }
  EXPECT_CALL(*channel_2_, SetPanel(zero_frame)).Times(1);
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
}

TEST_F(TestLightsDriverNode, InvalidFrameBeforeGrantNotCached)
{
  auto msg = CreateValidImageMsg("channel_1");
  msg->encoding = sensor_msgs::image_encodings::RGB8;
  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");

  std::vector<std::uint8_t> zero_frame(lights_driver_node_->GetNumLed("channel_1") * 4, 0);
  EXPECT_CALL(*channel_1_, SetPanel(zero_frame)).Times(1);
  EXPECT_CALL(*channel_1_, SetPanel(std::vector<std::uint8_t>(msg->data))).Times(0);
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
}

TEST_F(TestLightsDriverNode, FrameWithWrongDataSizeBeforeGrantNotCached)
{
  // Width and step match, but the data is one byte short and could not be converted on the grant.
  auto msg = CreateValidImageMsg("channel_1");
  msg->data.pop_back();
  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");

  std::vector<std::uint8_t> zero_frame(lights_driver_node_->GetNumLed("channel_1") * 4, 0);
  EXPECT_CALL(*channel_1_, SetPanel(zero_frame)).Times(1);
  EXPECT_CALL(*channel_1_, SetPanel(std::vector<std::uint8_t>(msg->data))).Times(0);
  EXPECT_NO_THROW(lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true)));
}

TEST_F(TestLightsDriverNode, GrantSurvivesFailedWrite)
{
  auto msg = CreateValidImageMsg("channel_1");
  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");

  ON_CALL(*channel_1_, SetPanel(testing::_))
    .WillByDefault(testing::Throw(std::runtime_error("SPI write failed")));
  EXPECT_NO_THROW(lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true)));
  EXPECT_TRUE(lights_driver_node_->GetLedControlGranted());
}

TEST_F(TestLightsDriverNode, OutputDisabledAtStartup)
{
  auto channel_1 = std::make_shared<MockAPA102::NiceMock>();
  auto channel_2 = std::make_shared<MockAPA102::NiceMock>();
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  options.parameter_overrides({rclcpp::Parameter("led_output_enabled", false)});
  DriverNodeWrapper node(channel_1, channel_2, options);

  // The grant still clears the strips, but no frame is written until the output is switched on.
  std::vector<std::uint8_t> zero_frame(node.GetNumLed("channel_1") * 4, 0);
  EXPECT_CALL(*channel_1, SetPanel(zero_frame)).Times(1);
  node.ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));

  auto msg = CreateValidImageMsg("channel_1");
  const std::vector<std::uint8_t> frame = msg->data;
  node.FrameCB(msg, channel_1, msg->header.stamp, "channel_1");
  testing::Mock::VerifyAndClearExpectations(channel_1.get());

  EXPECT_CALL(*channel_1, SetPanel(frame)).Times(1);
  EXPECT_TRUE(CallEnableLEDOutput(node, true));
}

TEST_F(TestLightsDriverNode, EnableBeforeAnyFrameWritesNothing)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, false));

  EXPECT_CALL(*channel_1_, SetPanel(testing::_)).Times(0);
  EXPECT_CALL(*channel_2_, SetPanel(testing::_)).Times(0);
  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, true));
}

TEST_F(TestLightsDriverNode, EnableLEDOutputCBReportsWriteFailure)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));

  ON_CALL(*channel_1_, SetPanel(testing::_))
    .WillByDefault(testing::Throw(std::ios_base::failure("SPI write failed")));

  EXPECT_FALSE(CallEnableLEDOutput(*lights_driver_node_, false));
  // The output stays on, so a retry writes the black frame again.
  testing::Mock::VerifyAndClear(channel_1_.get());
  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, false));
}

TEST_F(TestLightsDriverNode, EnableLEDOutputCBBlanksAfterPartialFailure)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
  auto msg_1 = CreateValidImageMsg("channel_1");
  const std::vector<std::uint8_t> frame_1 = msg_1->data;
  lights_driver_node_->FrameCB(msg_1, channel_1_, msg_1->header.stamp, "channel_1");
  auto msg_2 = CreateValidImageMsg("channel_2");
  lights_driver_node_->FrameCB(msg_2, channel_2_, msg_2->header.stamp, "channel_2");
  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, false));
  testing::Mock::VerifyAndClearExpectations(channel_1_.get());

  // Channel 1 is written, channel 2 fails: channel 1 must not keep the frame while the output
  // reports disabled.
  ON_CALL(*channel_2_, SetPanel(testing::_))
    .WillByDefault(testing::Throw(std::ios_base::failure("SPI write failed")));
  std::vector<std::uint8_t> zero_frame(lights_driver_node_->GetNumLed("channel_1") * 4, 0);
  {
    testing::InSequence sequence;
    EXPECT_CALL(*channel_1_, SetPanel(frame_1)).Times(1);
    EXPECT_CALL(*channel_1_, SetPanel(zero_frame)).Times(1);
  }
  EXPECT_FALSE(CallEnableLEDOutput(*lights_driver_node_, true));
}

TEST_F(TestLightsDriverNode, SetBrightnessCBRewritesLastFrame)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
  auto msg = CreateValidImageMsg("channel_1");
  const std::vector<std::uint8_t> frame = msg->data;
  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");

  EXPECT_CALL(*channel_1_, SetGlobalBrightness(testing::TypedEq<float>(0.5f))).Times(1);
  EXPECT_CALL(*channel_1_, SetPanel(frame)).Times(1);
  EXPECT_CALL(*channel_2_, SetPanel(testing::_)).Times(0);

  auto req = std::make_shared<SetLEDBrightnessSrv::Request>();
  auto res = std::make_shared<SetLEDBrightnessSrv::Response>();
  req->data = 0.5f;
  lights_driver_node_->SetBrightnessCB(req, res);
  EXPECT_TRUE(res->success);
}

bool CallSetBrightness(DriverNodeWrapper & node, const float brightness)
{
  auto req = std::make_shared<SetLEDBrightnessSrv::Request>();
  auto res = std::make_shared<SetLEDBrightnessSrv::Response>();
  req->data = brightness;
  node.SetBrightnessCB(req, res);
  return res->success;
}

TEST_F(TestLightsDriverNode, SetBrightnessCBWritesNothingWithoutControl)
{
  auto msg = CreateValidImageMsg("channel_1");
  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");

  EXPECT_CALL(*channel_1_, SetPanel(testing::_)).Times(0);
  EXPECT_CALL(*channel_2_, SetPanel(testing::_)).Times(0);
  EXPECT_TRUE(CallSetBrightness(*lights_driver_node_, 0.5f));
}

TEST_F(TestLightsDriverNode, SetBrightnessCBWritesNothingWhileOutputOff)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
  auto msg = CreateValidImageMsg("channel_1");
  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");
  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, false));
  testing::Mock::VerifyAndClearExpectations(channel_1_.get());

  EXPECT_CALL(*channel_1_, SetPanel(testing::_)).Times(0);
  EXPECT_CALL(*channel_2_, SetPanel(testing::_)).Times(0);
  EXPECT_TRUE(CallSetBrightness(*lights_driver_node_, 0.5f));
}

TEST_F(TestLightsDriverNode, SetBrightnessCBReportsWriteFailure)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
  auto msg = CreateValidImageMsg("channel_1");
  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");

  ON_CALL(*channel_1_, SetPanel(testing::_))
    .WillByDefault(testing::Throw(std::ios_base::failure("SPI write failed")));
  auto req = std::make_shared<SetLEDBrightnessSrv::Request>();
  auto res = std::make_shared<SetLEDBrightnessSrv::Response>();
  req->data = 0.5f;
  lights_driver_node_->SetBrightnessCB(req, res);

  // The brightness is applied, only the write failed.
  EXPECT_FALSE(res->success);
  EXPECT_NE(std::string::npos, res->message.find("writing the LED strips failed"));
}

TEST_F(TestLightsDriverNode, FrameCBDataSize)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
  auto msg = CreateValidImageMsg("channel_1");
  msg->data.pop_back();

  EXPECT_CALL(*channel_1_, SetPanel(testing::_)).Times(0);
  lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1");

  const auto status = lights_driver_node_->DiagnoseLights();
  EXPECT_EQ("1", GetDiagnosticValue(status, "Frames dropped since the last report"));
  EXPECT_EQ("wrong image data size", GetDiagnosticValue(status, "Last drop reason"));
}

TEST_F(TestLightsDriverNode, FrameCBWriteFailureRaisesError)
{
  lights_driver_node_->ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));
  auto msg = CreateValidImageMsg("channel_1");

  ON_CALL(*channel_1_, SetPanel(testing::_))
    .WillByDefault(testing::Throw(std::ios_base::failure("SPI write failed")));
  EXPECT_NO_THROW(lights_driver_node_->FrameCB(msg, channel_1_, msg->header.stamp, "channel_1"));

  auto status = lights_driver_node_->DiagnoseLights();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
  EXPECT_EQ("1", GetDiagnosticValue(status, "Frames dropped since the last report"));
  EXPECT_EQ("SPI write failed", GetDiagnosticValue(status, "Last drop reason"));

  // Per report: a report without a failed write is OK again.
  status = lights_driver_node_->DiagnoseLights();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
}

TEST_F(TestLightsDriverNode, DiagnoseLightsCountsDroppedFrames)
{
  auto channel_1 = std::make_shared<MockAPA102::NiceMock>();
  auto channel_2 = std::make_shared<MockAPA102::NiceMock>();
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  DriverNodeWrapper node(channel_1, channel_2, options);
  node.ToggleLEDControlCB(CreateSetBoolSrvFuture(true, true));

  auto status = node.DiagnoseLights();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("0", GetDiagnosticValue(status, "Frames dropped since the last report"));
  EXPECT_EQ("none", GetDiagnosticValue(status, "Last drop reason"));

  auto drop_frames = [&](const int count) {
    for (int i = 0; i < count; ++i) {
      auto msg = CreateValidImageMsg("channel_1");
      msg->width = node.GetNumLed("channel_1") + 1;
      node.FrameCB(msg, channel_1, msg->header.stamp, "channel_1");
    }
  };

  // Up to the threshold the drops are reported, but the task stays OK.
  drop_frames(2);
  status = node.DiagnoseLights();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("2", GetDiagnosticValue(status, "Frames dropped since the last report"));

  drop_frames(3);
  status = node.DiagnoseLights();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
  EXPECT_EQ("3", GetDiagnosticValue(status, "Frames dropped since the last report"));
  EXPECT_EQ("wrong image width", GetDiagnosticValue(status, "Last drop reason"));

  // The count is per report.
  status = node.DiagnoseLights();
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
  EXPECT_EQ("0", GetDiagnosticValue(status, "Frames dropped since the last report"));
  EXPECT_EQ("none", GetDiagnosticValue(status, "Last drop reason"));
}

TEST_F(TestLightsDriverNode, DiagnoseLightsShowsOutputState)
{
  auto status = lights_driver_node_->DiagnoseLights();
  EXPECT_EQ("enabled", GetDiagnosticValue(status, "LED output"));
  EXPECT_FLOAT_EQ(1.0f, std::stof(GetDiagnosticValue(status, "Brightness")));

  EXPECT_TRUE(CallEnableLEDOutput(*lights_driver_node_, false));
  status = lights_driver_node_->DiagnoseLights();
  EXPECT_EQ("disabled", GetDiagnosticValue(status, "LED output"));
}

TEST_F(TestLightsDriverNode, RetryForeverWaitsWithoutService)
{
  auto options = IsolatedOptions("retry_forever_without_service");
  options.parameter_overrides({rclcpp::Parameter("led_control_retry_forever", true)});
  auto channel_1 = std::make_shared<MockAPA102::NiceMock>();
  auto channel_2 = std::make_shared<MockAPA102::NiceMock>();
  auto node = std::make_shared<DriverNodeWrapper>(channel_1, channel_2, options);

  // No LED control service exists, so every tick only polls it. The bounded default would throw
  // after three attempts.
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 10; ++i) {
    EXPECT_NO_THROW(node->InitializationTimerCB());
  }
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1));
  EXPECT_FALSE(node->GetLedControlPending());
  EXPECT_FALSE(node->GetLedControlGranted());
}

// A hardware LED control service that counts requests and answers each with `success`, or never
// answers when `respond` is false.
class LEDControlServer
{
public:
  LEDControlServer(const bool success, const bool respond, const std::string & ns)
  : node_(std::make_shared<rclcpp::Node>("led_control_server", ns)),
    success_(success),
    respond_(respond)
  {
    service_ = node_->create_service<SetBoolSrv>(
      "hardware/led_control_enable", [this](
                                       const std::shared_ptr<rmw_request_id_t> header,
                                       const std::shared_ptr<SetBoolSrv::Request>) {
        calls_++;
        if (respond_) {
          SetBoolSrv::Response response;
          response.success = success_;
          service_->send_response(*header, response);
        }
      });
  }

  rclcpp::Node::SharedPtr GetNode() const { return node_; }
  int GetCalls() const { return calls_.load(); }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Service<SetBoolSrv>::SharedPtr service_;
  const bool success_;
  const bool respond_;
  std::atomic<int> calls_{0};
};

class TestLightsDriverNodeLEDControl : public testing::Test
{
protected:
  void CreateNodes(const bool retry_forever, const bool success, const bool respond)
  {
    auto options = IsolatedOptions("led_control");
    options.parameter_overrides({rclcpp::Parameter("led_control_retry_forever", retry_forever)});
    channel_1_ = std::make_shared<MockAPA102::NiceMock>();
    channel_2_ = std::make_shared<MockAPA102::NiceMock>();
    node_ = std::make_shared<DriverNodeWrapper>(channel_1_, channel_2_, options);
    server_ = std::make_unique<LEDControlServer>(success, respond, UniqueNamespace("led_control"));
    executor_.add_node(node_);
    executor_.add_node(server_->GetNode());
  }

  // Calls the timer callback (when tick is set) and spins until the condition holds.
  bool SpinUntil(
    const std::function<bool()> & condition, const bool tick,
    const std::chrono::milliseconds timeout = std::chrono::milliseconds(5000))
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (tick) {
        node_->InitializationTimerCB();
      }
      executor_.spin_some();
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<MockAPA102> channel_1_;
  std::shared_ptr<MockAPA102> channel_2_;
  std::shared_ptr<DriverNodeWrapper> node_;
  std::unique_ptr<LEDControlServer> server_;
};

TEST_F(TestLightsDriverNodeLEDControl, BoundedAttemptsThrowAfterThreeRefusals)
{
  CreateNodes(false, false, true);

  for (int attempt = 1; attempt <= 3; ++attempt) {
    ASSERT_NO_THROW(node_->InitializationTimerCB());
    ASSERT_TRUE(SpinUntil(
      [this, attempt]() {
        return server_->GetCalls() == attempt && !node_->GetLedControlPending();
      },
      false));
  }

  EXPECT_THROW(node_->InitializationTimerCB(), std::runtime_error);
  EXPECT_EQ(3, server_->GetCalls());
  EXPECT_FALSE(node_->GetLedControlGranted());
}

TEST_F(TestLightsDriverNodeLEDControl, RetryForeverResendsRefusalOnlyAfterResponseTimeout)
{
  CreateNodes(true, false, true);

  ASSERT_TRUE(SpinUntil(
    [this]() { return server_->GetCalls() == 1 && !node_->GetLedControlPending(); }, true));

  // The default path would send the next request on the next tick.
  EXPECT_FALSE(
    SpinUntil([this]() { return server_->GetCalls() > 1; }, true, std::chrono::milliseconds(500)));

  node_->BackdateLedControlCall(std::chrono::seconds(4));
  EXPECT_TRUE(SpinUntil([this]() { return server_->GetCalls() == 2; }, true));
  EXPECT_FALSE(node_->GetLedControlGranted());
}

TEST_F(TestLightsDriverNodeLEDControl, RetryForeverResendsAfterResponseTimeout)
{
  CreateNodes(true, false, false);

  ASSERT_TRUE(SpinUntil([this]() { return server_->GetCalls() == 1; }, true));
  EXPECT_TRUE(node_->GetLedControlPending());

  EXPECT_FALSE(
    SpinUntil([this]() { return server_->GetCalls() > 1; }, true, std::chrono::milliseconds(500)));
  EXPECT_TRUE(node_->GetLedControlPending());

  node_->BackdateLedControlCall(std::chrono::seconds(4));
  EXPECT_TRUE(SpinUntil([this]() { return server_->GetCalls() == 2; }, true));
  EXPECT_TRUE(node_->GetLedControlPending());
  EXPECT_EQ(2u, node_->GetInitializationAttempt());

  node_->BackdateLedControlCall(std::chrono::seconds(4));
  EXPECT_TRUE(SpinUntil([this]() { return server_->GetCalls() == 3; }, true));

  // Each timed-out request was dropped from the client, only the last one is still pending.
  EXPECT_EQ(1u, node_->PruneLEDControlRequests());
}

TEST_F(TestLightsDriverNodeLEDControl, RetryForeverStopsOnGrant)
{
  CreateNodes(true, true, true);

  ASSERT_TRUE(SpinUntil([this]() { return node_->GetLedControlGranted(); }, true));
  EXPECT_NO_THROW(node_->InitializationTimerCB());
  EXPECT_EQ(1, server_->GetCalls());
}

// ### spi_speed_hz tests ###

class TestLightsDriverNodeSPISpeed : public testing::Test
{
protected:
  std::unique_ptr<DriverNodeWrapper> CreateNode(const std::int64_t spi_speed_hz)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("spi_speed_hz", spi_speed_hz)});
    return std::make_unique<DriverNodeWrapper>(channel_1_, channel_2_, options);
  }

  void ExpectSPISpeed(const std::uint32_t speed)
  {
    EXPECT_CALL(*channel_1_, SetSPISpeed(speed)).Times(1);
    EXPECT_CALL(*channel_2_, SetSPISpeed(speed)).Times(1);
  }

  void VerifyChannels()
  {
    testing::Mock::VerifyAndClearExpectations(channel_1_.get());
    testing::Mock::VerifyAndClearExpectations(channel_2_.get());
  }

  std::shared_ptr<MockAPA102> channel_1_ = std::make_shared<MockAPA102::NiceMock>();
  std::shared_ptr<MockAPA102> channel_2_ = std::make_shared<MockAPA102::NiceMock>();
};

TEST_F(TestLightsDriverNodeSPISpeed, DefaultClock)
{
  ExpectSPISpeed(800000);
  DriverNodeWrapper node(channel_1_, channel_2_);
  EXPECT_EQ(0, node.get_parameter("spi_speed_hz").as_int());
}

TEST_F(TestLightsDriverNodeSPISpeed, ClockSetAtStartup)
{
  for (const std::int64_t speed : {100000, 1000000, 20000000}) {
    ExpectSPISpeed(speed);
    CreateNode(speed);
    VerifyChannels();
  }
}

TEST_F(TestLightsDriverNodeSPISpeed, InvalidClockAtStartupThrows)
{
  for (const std::int64_t speed : {-1, 1, 99999, 20000001}) {
    EXPECT_TRUE(husarion_ugv_utils::test_utils::IsMessageThrown<std::exception>(
      [&]() { CreateNode(speed); }, "spi_speed_hz must be 0 or between 100000 and 20000000"))
      << speed;
  }
}

TEST_F(TestLightsDriverNodeSPISpeed, ClockChangedAtRuntime)
{
  auto node = CreateNode(0);

  ExpectSPISpeed(1000000);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("spi_speed_hz", 1000000)).successful);
  VerifyChannels();

  ExpectSPISpeed(800000);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("spi_speed_hz", 0)).successful);
}

TEST_F(TestLightsDriverNodeSPISpeed, InvalidClockAtRuntimeKeepsTheOldOne)
{
  auto node = CreateNode(1000000);

  EXPECT_CALL(*channel_1_, SetSPISpeed(testing::_)).Times(0);
  EXPECT_CALL(*channel_2_, SetSPISpeed(testing::_)).Times(0);
  for (const std::int64_t speed : {-1, 1, 99999, 20000001}) {
    const auto result = node->set_parameter(rclcpp::Parameter("spi_speed_hz", speed));
    EXPECT_FALSE(result.successful) << speed;
    EXPECT_THAT(result.reason, testing::HasSubstr("spi_speed_hz must be 0 or between"));
  }
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("spi_speed_hz", "fast")).successful);
  EXPECT_EQ(1000000, node->get_parameter("spi_speed_hz").as_int());
}

TEST(TestLightsDriverNodeShutdownHook, DestroyedNodeLeavesNoHook)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  const auto hooks_before = context->get_on_shutdown_callbacks().size();

  {
    rclcpp::NodeOptions options;
    options.context(context);
    auto node = std::make_shared<DriverNodeWrapper>(
      std::make_shared<MockAPA102::NiceMock>(), std::make_shared<MockAPA102::NiceMock>(), options);
    EXPECT_EQ(hooks_before + 1, context->get_on_shutdown_callbacks().size());
  }

  EXPECT_EQ(hooks_before, context->get_on_shutdown_callbacks().size());
  EXPECT_NO_THROW(context->shutdown("test"));
}

TEST(TestLightsDriverNodeShutdownHook, ThrowingConstructorLeavesNoHook)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  const auto hooks_before = context->get_on_shutdown_callbacks().size();

  // Rejected by the parameter listener in the constructor body, after the point where the hook used
  // to be registered.
  rclcpp::NodeOptions options;
  options.context(context);
  options.parameter_overrides({rclcpp::Parameter("global_brightness", 2.0)});
  EXPECT_ANY_THROW(std::make_shared<DriverNodeWrapper>(
    std::make_shared<MockAPA102::NiceMock>(), std::make_shared<MockAPA102::NiceMock>(), options));

  EXPECT_EQ(hooks_before, context->get_on_shutdown_callbacks().size());
  EXPECT_NO_THROW(context->shutdown("test"));
}

TEST(TestLightsDriverNodeShutdownHook, ShutdownClearsLEDs)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions options;
  options.context(context);
  auto channel_1 = std::make_shared<MockAPA102::NiceMock>();
  auto channel_2 = std::make_shared<MockAPA102::NiceMock>();
  auto node = std::make_shared<DriverNodeWrapper>(channel_1, channel_2, options);

  EXPECT_CALL(*channel_1, SetPanel(std::vector<std::uint8_t>(node->GetNumLed("channel_1") * 4, 0)))
    .Times(1);
  EXPECT_CALL(*channel_2, SetPanel(std::vector<std::uint8_t>(node->GetNumLed("channel_2") * 4, 0)))
    .Times(1);
  context->shutdown("test");
}

int main(int argc, char ** argv)
{
  rclcpp::init(0, nullptr);
  testing::InitGoogleTest(&argc, argv);

  int result = RUN_ALL_TESTS();

  rclcpp::shutdown();
  return result;
}
