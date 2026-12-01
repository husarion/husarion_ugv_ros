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

#include <cstddef>
#include <cstdint>
#include <ostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "yaml-cpp/yaml.h"

#include "husarion_ugv_lights/animation/countdown_bar_animation.hpp"

using husarion_ugv_lights::CountdownBarAnimation;

namespace
{
constexpr std::size_t kNumLed = 10;
constexpr float kFrequency = 10.0f;

struct Pixel
{
  std::uint8_t r, g, b, a;
  bool operator==(const Pixel & other) const
  {
    return r == other.r && g == other.g && b == other.b && a == other.a;
  }
};

std::ostream & operator<<(std::ostream & os, const Pixel & p)
{
  return os << "(" << int(p.r) << "," << int(p.g) << "," << int(p.b) << "," << int(p.a) << ")";
}

constexpr Pixel kAmber{0xFF, 0xAA, 0x00, 255};
constexpr Pixel kRed{0xFF, 0x00, 0x00, 255};
constexpr Pixel kBlack{0, 0, 0, 255};
constexpr Pixel kTransparent{0, 0, 0, 0};

std::vector<Pixel> ToPixels(const std::vector<std::uint8_t> & frame)
{
  std::vector<Pixel> pixels;
  for (std::size_t i = 0; i + 3 < frame.size(); i += 4) {
    pixels.push_back({frame[i], frame[i + 1], frame[i + 2], frame[i + 3]});
  }
  return pixels;
}

// Number of leading pixels of the given color, all the others have to be opaque black.
std::size_t BarLength(const std::vector<Pixel> & pixels, const Pixel & color)
{
  std::size_t len = 0;
  while (len < pixels.size() && pixels[len] == color) {
    len++;
  }
  for (std::size_t i = len; i < pixels.size(); i++) {
    EXPECT_EQ(kBlack, pixels[i]) << "pixel " << i;
  }
  return len;
}
}  // namespace

class TestCountdownBarAnimation : public testing::Test
{
protected:
  void Init(const YAML::Node & description = YAML::Node())
  {
    animation_.Initialize(description, kNumLed, kFrequency);
  }

  // Plays the animation in a loop, the way a repeating layer does.
  std::vector<Pixel> Step()
  {
    if (animation_.IsFinished()) {
      animation_.Reset();
    }
    animation_.Update();
    return ToPixels(animation_.GetFrame());
  }

  void Skip(const std::size_t frames)
  {
    for (std::size_t i = 0; i < frames; i++) {
      Step();
    }
  }

  CountdownBarAnimation animation_;
};

TEST_F(TestCountdownBarAnimation, InitializeDefaults) { EXPECT_NO_THROW(Init()); }

TEST_F(TestCountdownBarAnimation, InitializeInvalid)
{
  YAML::Node description;
  description["color"] = 0x1000000;
  EXPECT_THROW(Init(description), std::out_of_range);

  description = YAML::Node();
  description["warning_color"] = "red";
  EXPECT_THROW(Init(description), std::runtime_error);

  description = YAML::Node();
  description["warning_time"] = -1.0;
  EXPECT_THROW(Init(description), std::out_of_range);

  description = YAML::Node();
  description["blink_frequency"] = 0.0;
  EXPECT_THROW(Init(description), std::out_of_range);

  // Above half the controller frequency a blink has no off frame.
  description["blink_frequency"] = 6.0;
  EXPECT_THROW(Init(description), std::out_of_range);

  description = YAML::Node();
  description["duration"] = 11.0;
  EXPECT_THROW(Init(description), std::runtime_error);
}

TEST_F(TestCountdownBarAnimation, CustomColors)
{
  YAML::Node description;
  description["color"] = 0x00FF00;
  description["warning_color"] = 0x0000FF;
  Init(description);
  animation_.SetParam("60 60");
  EXPECT_EQ(kNumLed, BarLength(Step(), Pixel{0, 0xFF, 0, 255}));
  animation_.SetParam("5 60");
  EXPECT_EQ(1u, BarLength(Step(), Pixel{0, 0, 0xFF, 255}));
}

TEST_F(TestCountdownBarAnimation, BarLengthFollowsRemainingTime)
{
  Init();
  const std::vector<std::pair<std::string, std::size_t>> cases = {
    {"100 100", 10}, {"75 100", 8}, {"50 100", 5}, {"31 100", 4}, {"11 100", 2}};
  for (const auto & [param, expected] : cases) {
    animation_.SetParam(param);
    EXPECT_EQ(expected, BarLength(Step(), kAmber)) << param;
  }
}

TEST_F(TestCountdownBarAnimation, BarShrinksOverTime)
{
  Init();
  animation_.SetParam("100 100");
  EXPECT_EQ(kNumLed, BarLength(Step(), kAmber));

  // 50 s later, over many loops of the 1 s animation.
  Skip(500 - 1);
  EXPECT_EQ(5u, BarLength(Step(), kAmber));
  Skip(390 - 1);
  EXPECT_EQ(2u, BarLength(Step(), kAmber));
}

TEST_F(TestCountdownBarAnimation, BlinksInWarningTime)
{
  Init();
  animation_.SetParam("10 60");

  // 2 Hz at 10 Hz: 3 frames on, 2 off (the half period is 2.5 frames).
  const std::vector<bool> expected = {true, true, true, false, false,
                                      true, true, true, false, false};
  for (std::size_t i = 0; i < expected.size(); i++) {
    const auto pixels = Step();
    if (expected[i]) {
      EXPECT_EQ(2u, BarLength(pixels, kRed)) << "frame " << i;
    } else {
      EXPECT_EQ(0u, BarLength(pixels, kRed)) << "frame " << i;
    }
  }
}

TEST_F(TestCountdownBarAnimation, NoBlinkWithoutWarningTime)
{
  YAML::Node description;
  description["warning_time"] = 0.0;
  Init(description);
  animation_.SetParam("5 60");
  for (int i = 0; i < 10; i++) {
    EXPECT_EQ(1u, BarLength(Step(), kAmber));
  }
}

TEST_F(TestCountdownBarAnimation, TransparentWhenOver)
{
  Init();
  animation_.SetParam("0 60");
  EXPECT_EQ(std::vector<Pixel>(kNumLed, kTransparent), Step());

  animation_.SetParam("0.5 60");
  EXPECT_NE(std::vector<Pixel>(kNumLed, kTransparent), Step());
  Skip(4);
  EXPECT_EQ(std::vector<Pixel>(kNumLed, kTransparent), Step());
}

TEST_F(TestCountdownBarAnimation, NegativeRemainingIsOver)
{
  Init();
  animation_.SetParam("-3 60");
  EXPECT_EQ(std::vector<Pixel>(kNumLed, kTransparent), Step());
}

TEST_F(TestCountdownBarAnimation, RemainingAboveTotalIsFullBar)
{
  Init();
  animation_.SetParam("90 60");
  EXPECT_EQ(kNumLed, BarLength(Step(), kAmber));
  // Clamped to the total: half of it is left after 30 s.
  Skip(300 - 1);
  EXPECT_EQ(5u, BarLength(Step(), kAmber));
}

TEST_F(TestCountdownBarAnimation, NonPositiveTotalUsesRemaining)
{
  Init();
  animation_.SetParam("40 0");
  EXPECT_EQ(kNumLed, BarLength(Step(), kAmber));
  animation_.SetParam("40 -5");
  EXPECT_EQ(kNumLed, BarLength(Step(), kAmber));
}

TEST_F(TestCountdownBarAnimation, InvalidParamThrowsAndKeepsCountdown)
{
  Init();
  animation_.SetParam("50 100");
  for (const std::string param :
       {"", "abc", "10", "10 abc", "10 20 30", "nan 60", "10 inf", "60s 60"}) {
    EXPECT_THROW(animation_.SetParam(param), std::runtime_error) << param;
  }
  EXPECT_EQ(5u, BarLength(Step(), kAmber));
}

TEST_F(TestCountdownBarAnimation, InvalidParamBeforeAnyValidIsTransparent)
{
  Init();
  EXPECT_THROW(animation_.SetParam("abc"), std::runtime_error);
  EXPECT_EQ(std::vector<Pixel>(kNumLed, kTransparent), Step());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
