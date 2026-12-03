// Copyright 2026 Husarion sp. z o.o.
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

#include "husarion_ugv_lights/animation/countdown_bar_animation.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "yaml-cpp/yaml.h"

#include "husarion_ugv_utils/yaml_utils.hpp"

namespace husarion_ugv_lights
{

void CountdownBarAnimation::Initialize(
  const YAML::Node & animation_description, const std::size_t num_led,
  const float controller_frequency)
{
  YAML::Node description = YAML::Clone(animation_description);
  if (!description["duration"]) {
    description["duration"] = kDefaultDuration;
  }
  Animation::Initialize(description, num_led, controller_frequency);
  controller_frequency_ = controller_frequency;

  color_ = ParseColor(description, "color", kDefaultColor);
  warning_color_ = ParseColor(description, "warning_color", kDefaultWarningColor);

  warning_time_ = husarion_ugv_utils::GetYAMLKeyValue<float>(
    description, "warning_time", kDefaultWarningTime);
  if (!std::isfinite(warning_time_) || warning_time_ < 0.0f) {
    throw std::out_of_range("warning_time has to be a non-negative number");
  }

  blink_frequency_ = husarion_ugv_utils::GetYAMLKeyValue<float>(
    description, "blink_frequency", kDefaultBlinkFrequency);
  // Each blink needs at least one frame on and one off.
  if (
    !std::isfinite(blink_frequency_) || blink_frequency_ <= 0.0f ||
    blink_frequency_ > controller_frequency / 2.0f) {
    throw std::out_of_range(
      "blink_frequency has to be positive and at most half the controller frequency");
  }

  remaining_time_ = 0.0f;
  total_time_ = 1.0f;
  ticks_ = 0;
}

void CountdownBarAnimation::SetParam(const std::string & param)
{
  std::istringstream stream(param);
  float remaining = 0.0f;
  float total = 0.0f;
  std::string rest;
  if (
    !(stream >> remaining >> total) || (stream >> rest) || !std::isfinite(remaining) ||
    !std::isfinite(total)) {
    throw std::runtime_error("Invalid param '" + param + "', expected '<remaining_s> <total_s>'");
  }

  if (total <= 0.0f) {
    total = std::max(remaining, 0.0f);
  }
  remaining_time_ = std::clamp(remaining, 0.0f, total);
  total_time_ = total;
  ticks_ = 0;
}

float CountdownBarAnimation::GetRemainingTime() const
{
  return std::max(0.0f, remaining_time_ - static_cast<float>(ticks_) / controller_frequency_);
}

std::vector<std::uint8_t> CountdownBarAnimation::UpdateFrame()
{
  const auto num_led = GetNumberOfLeds();
  const float remaining = GetRemainingTime();
  const std::size_t tick = ticks_++;

  if (remaining <= 0.0f || total_time_ <= 0.0f) {
    return std::vector<std::uint8_t>(num_led * kRGBAColorLen, 0);
  }

  std::uint32_t color = color_;
  bool lit = true;
  if (remaining <= warning_time_) {
    color = warning_color_;
    const float blink_period_ticks = controller_frequency_ / blink_frequency_;
    lit = std::fmod(static_cast<float>(tick), blink_period_ticks) < blink_period_ticks / 2.0f;
  }

  const auto bar_len =
    lit ? static_cast<std::size_t>(std::ceil(std::min(remaining / total_time_, 1.0f) * num_led))
        : 0;

  std::vector<std::uint8_t> frame;
  frame.reserve(num_led * kRGBAColorLen);
  for (std::size_t i = 0; i < num_led; i++) {
    const std::uint32_t pixel = i < bar_len ? color : 0;
    frame.push_back((pixel >> 16) & 0xFF);
    frame.push_back((pixel >> 8) & 0xFF);
    frame.push_back(pixel & 0xFF);
    frame.push_back(255);
  }
  return frame;
}

std::uint32_t CountdownBarAnimation::ParseColor(
  const YAML::Node & animation_description, const std::string & key,
  const std::uint32_t default_value)
{
  const auto color = husarion_ugv_utils::GetYAMLKeyValue<std::uint32_t>(
    animation_description, key, default_value);
  if (color > 0xFFFFFF) {
    throw std::out_of_range(key + " has to be an RGB value between 0x000000 and 0xFFFFFF");
  }
  return color;
}

}  // namespace husarion_ugv_lights

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(husarion_ugv_lights::CountdownBarAnimation, husarion_ugv_lights::Animation)
