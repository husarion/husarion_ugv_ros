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
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "husarion_ugv_localization/heading_alignment.hpp"

using husarion_ugv_localization::AlignmentParams;
using husarion_ugv_localization::AlignmentSample;
using husarion_ugv_localization::HeadingAligner;
using husarion_ugv_localization::NormalizeAngle;
using husarion_ugv_localization::Point2;

namespace
{
constexpr double kDeg = M_PI / 180.0;
const AlignmentParams kParams{2.0, 60.0, 3.0 * kDeg, 20.0};

// Odometry track sampled at 1 Hz; the GPS track is the same path rotated into ENU plus an offset.
std::vector<AlignmentSample> MakeTrack(
  double rotation, double speed, double yaw_rate, int seconds, double noise_stddev,
  double random_walk_stddev, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, noise_stddev);
  std::normal_distribution<double> walk(0.0, random_walk_stddev);
  std::vector<AlignmentSample> track;
  double x = 0.0, y = 0.0, yaw = 0.3, bias_x = 0.0, bias_y = 0.0;
  for (int t = 0; t < seconds; ++t) {
    bias_x += walk(rng);
    bias_y += walk(rng);
    const double gx = std::cos(rotation) * x - std::sin(rotation) * y + 100.0 + bias_x + noise(rng);
    const double gy = std::sin(rotation) * x + std::cos(rotation) * y - 40.0 + bias_y + noise(rng);
    track.push_back(AlignmentSample{static_cast<double>(t), Point2{gx, gy}, Point2{x, y}});
    x += speed * std::cos(yaw);
    y += speed * std::sin(yaw);
    yaw += yaw_rate;
  }
  return track;
}

HeadingAligner Feed(const std::vector<AlignmentSample> & track)
{
  HeadingAligner aligner(kParams);
  for (const auto & s : track) {
    aligner.AddSample(s);
  }
  return aligner;
}
}  // namespace

TEST(HeadingAlignment, StraightLineWithoutNoise)
{
  const auto result = Feed(MakeTrack(1.2, 1.0, 0.0, 30, 0.0, 0.0, 1)).Fit();
  ASSERT_TRUE(result.accepted);
  EXPECT_NEAR(NormalizeAngle(result.rotation - 1.2), 0.0, 1e-9);
}

TEST(HeadingAlignment, ArcWithMeasuredNoiseLevel)
{
  // 0.05 m white noise and a 0.05 m/s random walk give ~0.3 m over 30 s, as measured on Lynx.
  for (unsigned seed = 0; seed < 20; ++seed) {
    const auto result = Feed(MakeTrack(-2.5, 1.0, 0.03, 30, 0.05, 0.05, seed)).Fit();
    ASSERT_TRUE(result.accepted) << "seed " << seed;
    EXPECT_LT(std::abs(NormalizeAngle(result.rotation + 2.5)), 3.0 * kDeg) << "seed " << seed;
  }
}

TEST(HeadingAlignment, ReversingIsHandled)
{
  const auto result = Feed(MakeTrack(0.7, -1.0, 0.0, 30, 0.0, 0.0, 2)).Fit();
  ASSERT_TRUE(result.accepted);
  EXPECT_NEAR(NormalizeAngle(result.rotation - 0.7), 0.0, 1e-9);
}

TEST(HeadingAlignment, ShortBaselineIsRejected)
{
  const auto result = Feed(MakeTrack(0.0, 0.5, 0.0, 30, 0.0, 0.0, 3)).Fit();
  EXPECT_LT(result.baseline, kParams.min_baseline_m);
  EXPECT_FALSE(result.accepted);
}

TEST(HeadingAlignment, StandingStillIsRejected)
{
  const auto result = Feed(MakeTrack(0.0, 0.0, 0.0, 30, 2.5, 0.0, 4)).Fit();
  EXPECT_FALSE(result.accepted);
}

TEST(HeadingAlignment, GpsJumpIsRejected)
{
  auto track = MakeTrack(0.4, 1.0, 0.0, 30, 0.0, 0.0, 5);
  for (std::size_t i = 15; i < track.size(); ++i) {
    track[i].gps.x += 10.0;
  }
  EXPECT_FALSE(Feed(track).Fit().accepted);
}

TEST(HeadingAlignment, OldSamplesLeaveTheWindow)
{
  HeadingAligner aligner(kParams);
  for (const auto & s : MakeTrack(0.0, 1.0, 0.0, 120, 0.0, 0.0, 6)) {
    aligner.AddSample(s);
  }
  EXPECT_EQ(aligner.Size(), 61u);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
