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
#include <limits>
#include <random>

#include <gtest/gtest.h>

#include "husarion_ugv_localization/stationary_detector.hpp"

using husarion_ugv_localization::StationaryDetector;
using husarion_ugv_localization::StationaryParams;

namespace
{
const StationaryParams kParams{0.005, 0.01, 0.02, 0.5, 0.2};
constexpr double kDt = 0.01;

// Feeds wheel odometry and gyro at 100 Hz from t0 to t1.
void Feed(
  StationaryDetector & detector, double t0, double t1, double vx, double wz_wheels, double gyro,
  double gyro_noise = 0.0, unsigned seed = 1)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, gyro_noise > 0.0 ? gyro_noise : 1e-12);
  for (double t = t0; t < t1; t += kDt) {
    detector.AddWheelTwist(t, vx, wz_wheels);
    detector.AddGyro(t, gyro + (gyro_noise > 0.0 ? noise(rng) : 0.0));
  }
}
}  // namespace

TEST(StationaryDetector, NotStationaryWithoutData)
{
  StationaryDetector detector(kParams);
  EXPECT_FALSE(detector.IsStationary(10.0));
}

TEST(StationaryDetector, StationaryOnlyAfterHoldTime)
{
  StationaryDetector detector(kParams);
  Feed(detector, 0.0, 0.3, 0.0, 0.0, 0.0);
  EXPECT_FALSE(detector.IsStationary(0.3));
  Feed(detector, 0.3, 0.6, 0.0, 0.0, 0.0);
  EXPECT_TRUE(detector.IsStationary(0.6));
}

TEST(StationaryDetector, WheelMotionResetsHoldTime)
{
  StationaryDetector detector(kParams);
  Feed(detector, 0.0, 2.0, 0.0, 0.0, 0.0);
  ASSERT_TRUE(detector.IsStationary(2.0));
  Feed(detector, 2.0, 2.1, 0.2, 0.0, 0.0);
  Feed(detector, 2.1, 2.4, 0.0, 0.0, 0.0);
  EXPECT_FALSE(detector.IsStationary(2.4));
  Feed(detector, 2.4, 2.7, 0.0, 0.0, 0.0);
  EXPECT_TRUE(detector.IsStationary(2.7));
}

TEST(StationaryDetector, WheelTurnInPlaceIsMotion)
{
  StationaryDetector detector(kParams);
  Feed(detector, 0.0, 2.0, 0.0, 0.5, 0.0);
  EXPECT_FALSE(detector.IsStationary(2.0));
}

TEST(StationaryDetector, GyroBiasAndVibrationStillCountAsStationary)
{
  // Lynx at rest: bias ~3e-4 rad/s, vibration noise ~6e-3 rad/s RMS.
  StationaryDetector detector(kParams);
  Feed(detector, 0.0, 5.0, 0.0, 0.0, 3e-4, 6e-3);
  EXPECT_TRUE(detector.IsStationary(5.0));
}

TEST(StationaryDetector, RotationWithLockedWheelsIsMotion)
{
  StationaryDetector detector(kParams);
  Feed(detector, 0.0, 2.0, 0.0, 0.0, 0.0);
  ASSERT_TRUE(detector.IsStationary(2.0));
  Feed(detector, 2.0, 4.0, 0.0, 0.0, 0.05);
  EXPECT_FALSE(detector.IsStationary(4.0));
}

TEST(StationaryDetector, StaleDataIsNotStationary)
{
  StationaryDetector detector(kParams);
  Feed(detector, 0.0, 2.0, 0.0, 0.0, 0.0);
  EXPECT_TRUE(detector.IsStationary(2.1));
  EXPECT_FALSE(detector.IsStationary(2.5));
}

TEST(StationaryDetector, MissingImuIsNotStationary)
{
  StationaryDetector detector(kParams);
  for (double t = 0.0; t < 2.0; t += kDt) {
    detector.AddWheelTwist(t, 0.0, 0.0);
  }
  EXPECT_FALSE(detector.IsStationary(2.0));
}

TEST(StationaryDetector, NonFiniteGyroIsMotion)
{
  StationaryDetector detector(kParams);
  Feed(detector, 0.0, 2.0, 0.0, 0.0, 0.0);
  detector.AddGyro(2.0, std::numeric_limits<double>::quiet_NaN());
  Feed(detector, 2.01, 2.3, 0.0, 0.0, 0.0);
  EXPECT_FALSE(detector.IsStationary(2.3));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

TEST(StationaryDetector, BackwardTimeJumpNeedsFreshHold)
{
  StationaryDetector detector(kParams);
  Feed(detector, 0.0, 100.0, 0.0, 0.0, 0.0);
  EXPECT_TRUE(detector.IsStationary(100.0));
  EXPECT_FALSE(detector.IsStationary(50.0));
  Feed(detector, 50.0, 50.3, 0.0, 0.0, 0.0);
  EXPECT_FALSE(detector.IsStationary(50.3));
  Feed(detector, 50.3, 50.6, 0.0, 0.0, 0.0);
  EXPECT_TRUE(detector.IsStationary(50.6));
}

// A jump shorter than data_timeout keeps the history on purpose: motion after the jump still
// counts at once, and without fresh samples the old ones expire within data_timeout as usual.
TEST(StationaryDetector, SmallBackwardTimeJumpStillDetectsMotion)
{
  StationaryDetector detector(kParams);
  Feed(detector, 0.0, 100.0, 0.0, 0.0, 0.0);
  EXPECT_TRUE(detector.IsStationary(100.0));
  Feed(detector, 99.9, 100.0, 0.5, 0.0, 0.0);
  EXPECT_FALSE(detector.IsStationary(100.0));
}

TEST(StationaryDetector, SmallBackwardTimeJumpExpiresWithoutFreshData)
{
  StationaryDetector detector(kParams);
  Feed(detector, 0.0, 100.0, 0.0, 0.0, 0.0);
  EXPECT_TRUE(detector.IsStationary(99.9));
  EXPECT_FALSE(detector.IsStationary(100.0 + kParams.data_timeout + kDt));
}
