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

#ifndef HUSARION_UGV_LIGHTS_HUSARION_UGV_LIGHTS_SPI_SPEED_VALIDATOR_HPP_
#define HUSARION_UGV_LIGHTS_HUSARION_UGV_LIGHTS_SPI_SPEED_VALIDATOR_HPP_

#include <cstdint>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tl/expected.hpp"

namespace husarion_ugv_lights
{

static constexpr std::int64_t kMinSPISpeedHz = 100000;
static constexpr std::int64_t kMaxSPISpeedHz = 20000000;

/**
 * @brief Validator of spi_speed_hz for generate_parameter_library, whose own bounds cannot accept 0
 * next to a range.
 */
inline tl::expected<void, std::string> ValidSPISpeed(const rclcpp::Parameter & parameter)
{
  const auto speed = parameter.as_int();
  if (speed == 0 || (speed >= kMinSPISpeedHz && speed <= kMaxSPISpeedHz)) {
    return {};
  }
  return tl::make_unexpected(
    parameter.get_name() + " must be 0 or between " + std::to_string(kMinSPISpeedHz) + " and " +
    std::to_string(kMaxSPISpeedHz) + ", got " + std::to_string(speed));
}

}  // namespace husarion_ugv_lights

#endif  // HUSARION_UGV_LIGHTS_HUSARION_UGV_LIGHTS_SPI_SPEED_VALIDATOR_HPP_
