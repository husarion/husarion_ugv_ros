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

#ifndef HUSARION_UGV_LIGHTS_HUSARION_UGV_LIGHTS_ANIMATION_COUNTDOWN_BAR_ANIMATION_HPP_
#define HUSARION_UGV_LIGHTS_HUSARION_UGV_LIGHTS_ANIMATION_COUNTDOWN_BAR_ANIMATION_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "yaml-cpp/yaml.h"

#include "husarion_ugv_lights/animation/animation.hpp"

namespace husarion_ugv_lights
{

/**
 * @brief A bar on an opaque black background that shrinks from full to empty as a countdown runs
 * out, blinking in the warning color at the end.
 *
 * The countdown comes in the param as "<remaining_s> <total_s>" and runs on the animation's own
 * frames, so it outlasts the 10 s limit of a single animation when the animation repeats. Once
 * the countdown is over, the frames are transparent.
 */
class CountdownBarAnimation : public Animation
{
public:
  CountdownBarAnimation() {}
  ~CountdownBarAnimation() {}

  void Initialize(
    const YAML::Node & animation_description, const std::size_t num_led,
    const float controller_frequency) override;

  void SetParam(const std::string & param) override;

  static constexpr std::uint32_t kDefaultColor = 0xFFAA00;
  static constexpr std::uint32_t kDefaultWarningColor = 0xFF0000;
  static constexpr float kDefaultWarningTime = 10.0f;
  static constexpr float kDefaultBlinkFrequency = 2.0f;
  // Length of one loop when the description gives no duration.
  static constexpr float kDefaultDuration = 1.0f;

protected:
  std::vector<std::uint8_t> UpdateFrame() override;

  float GetRemainingTime() const;

private:
  static std::uint32_t ParseColor(
    const YAML::Node & animation_description, const std::string & key,
    const std::uint32_t default_value);

  std::uint32_t color_ = kDefaultColor;
  std::uint32_t warning_color_ = kDefaultWarningColor;
  float warning_time_ = kDefaultWarningTime;
  float blink_frequency_ = kDefaultBlinkFrequency;
  float controller_frequency_ = 1.0f;

  float remaining_time_ = 0.0f;
  float total_time_ = 1.0f;
  std::size_t ticks_ = 0;
};

}  // namespace husarion_ugv_lights

#endif  // HUSARION_UGV_LIGHTS_HUSARION_UGV_LIGHTS_ANIMATION_COUNTDOWN_BAR_ANIMATION_HPP_
