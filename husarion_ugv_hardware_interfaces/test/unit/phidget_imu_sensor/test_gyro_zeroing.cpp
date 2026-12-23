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
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "husarion_ugv_hardware_interfaces/phidget_imu_sensor/gyro_zeroing.hpp"

using husarion_ugv_hardware_interfaces::GyroZeroing;
using State = GyroZeroing::State;
using std::chrono::milliseconds;

class TestGyroZeroing : public testing::Test
{
protected:
  static constexpr milliseconds kSampleTime{8};

  // Feeds alternating noise around `mean` for `duration`, stopping early when the state changes.
  void FeedUntilChange(
    const GyroZeroing::Vector & mean, const milliseconds duration, const double noise = 0.0003)
  {
    const auto state = zeroing_.GetState();
    for (const auto end = now_ + duration; now_ < end && zeroing_.GetState() == state;) {
      Feed(mean, noise);
    }
  }

  void Feed(const GyroZeroing::Vector & mean, const double noise = 0.0003)
  {
    now_ += kSampleTime;
    sign_ = -sign_;
    const double n = sign_ * noise;
    zeroing_.Update({mean[0] + n, mean[1] + n, mean[2] + n}, now_);
  }

  void ReachSettling()
  {
    FeedUntilChange({0.0, 0.0, 0.0}, milliseconds(2000));
    ASSERT_EQ(zeroing_.GetState(), State::ZERO_REQUIRED);
    zeroing_.ZeroRequested(now_);
  }

  GyroZeroing zeroing_;
  GyroZeroing::TimePoint now_{std::chrono::hours(1)};
  double sign_ = 1.0;
};

TEST_F(TestGyroZeroing, SucceedsOnlyAfterTheBoardHadTimeToZero)
{
  ReachSettling();
  const auto requested = now_;

  FeedUntilChange({0.0, 0.0, 0.0}, milliseconds(5000));
  EXPECT_EQ(zeroing_.GetState(), State::CHECKING);
  EXPECT_GE(now_ - requested, GyroZeroing::kSettleTime);

  FeedUntilChange({0.0, 0.0, 0.0}, milliseconds(5000));
  EXPECT_EQ(zeroing_.GetState(), State::SUCCEEDED);
  EXPECT_GE(now_ - requested, GyroZeroing::kSettleTime + GyroZeroing::kWindow);
}

TEST_F(TestGyroZeroing, StandingStillWithAnOffsetIsZeroed)
{
  FeedUntilChange({0.138, 0.012, -0.044}, milliseconds(1000));
  EXPECT_EQ(zeroing_.GetState(), State::ZERO_REQUIRED);
}

TEST_F(TestGyroZeroing, DoesNotZeroWhileMoving)
{
  FeedUntilChange({0.0, 0.0, 0.0}, milliseconds(10000), 0.1);
  EXPECT_EQ(zeroing_.GetState(), State::WAITING_FOR_STANDSTILL);

  FeedUntilChange({0.0, 0.0, 0.0}, milliseconds(1000));
  EXPECT_EQ(zeroing_.GetState(), State::ZERO_REQUIRED);
}

TEST_F(TestGyroZeroing, OffsetLeftByMotionIsZeroedAgain)
{
  ReachSettling();
  FeedUntilChange({0.138, 0.012, -0.044}, milliseconds(5000));
  FeedUntilChange({0.138, 0.012, -0.044}, milliseconds(5000));
  ASSERT_EQ(zeroing_.GetState(), State::WAITING_FOR_STANDSTILL);

  FeedUntilChange({0.138, 0.012, -0.044}, milliseconds(1000));
  ASSERT_EQ(zeroing_.GetState(), State::ZERO_REQUIRED);
  zeroing_.ZeroRequested(now_);
  FeedUntilChange({0.0, 0.0, 0.0}, milliseconds(5000));
  FeedUntilChange({0.0, 0.0, 0.0}, milliseconds(5000));
  EXPECT_EQ(zeroing_.GetState(), State::SUCCEEDED);
}

TEST_F(TestGyroZeroing, SteadyTurnIsNotAStandstill)
{
  FeedUntilChange({0.0, 0.0, 0.5}, milliseconds(5000));
  EXPECT_EQ(zeroing_.GetState(), State::WAITING_FOR_STANDSTILL);
}

TEST_F(TestGyroZeroing, MotionDuringTheCheckOnlyDelaysIt)
{
  ReachSettling();
  FeedUntilChange({0.0, 0.0, 0.0}, milliseconds(5000));
  ASSERT_EQ(zeroing_.GetState(), State::CHECKING);

  FeedUntilChange({0.0, 0.0, 0.0}, milliseconds(5000), 0.1);
  EXPECT_EQ(zeroing_.GetState(), State::CHECKING);
  EXPECT_NEAR(zeroing_.GetSpread(), 0.2, 1e-6);

  FeedUntilChange({0.0, 0.0, 0.0}, milliseconds(1000));
  EXPECT_EQ(zeroing_.GetState(), State::SUCCEEDED);
}

TEST_F(TestGyroZeroing, FailsAfterTheLastAttemptAndReportsTheOffset)
{
  const GyroZeroing::Vector offset{0.0, 0.0, -0.044};
  for (int i = 0; i < GyroZeroing::kMaxAttempts; i++) {
    ASSERT_FALSE(zeroing_.IsFinished());
    FeedUntilChange(offset, milliseconds(1000));
    ASSERT_EQ(zeroing_.GetState(), State::ZERO_REQUIRED);
    zeroing_.ZeroRequested(now_);
    FeedUntilChange(offset, milliseconds(5000));
    FeedUntilChange(offset, milliseconds(5000));
  }

  EXPECT_EQ(zeroing_.GetState(), State::FAILED);
  EXPECT_NEAR(zeroing_.GetOffset()[2], -0.044, 1e-4);

  zeroing_.Reset();
  EXPECT_EQ(zeroing_.GetState(), State::WAITING_FOR_STANDSTILL);
  EXPECT_TRUE(std::isnan(zeroing_.GetOffset()[2]));
}

TEST_F(TestGyroZeroing, ExactZerosAreNotAMeasurement)
{
  ReachSettling();
  FeedUntilChange({0.0, 0.0, 0.0}, milliseconds(10000), 0.0);
  EXPECT_EQ(zeroing_.GetState(), State::SETTLING);
}

TEST_F(TestGyroZeroing, FewSamplesAreNotEnough)
{
  Feed({0.0, 0.0, 0.0});
  now_ += milliseconds(1000);
  Feed({0.0, 0.0, 0.0});
  EXPECT_EQ(zeroing_.GetState(), State::WAITING_FOR_STANDSTILL);
}

TEST_F(TestGyroZeroing, NotFiniteDataIsNotAStandstill)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  FeedUntilChange({0.0, nan, 0.0}, milliseconds(5000));
  EXPECT_EQ(zeroing_.GetState(), State::WAITING_FOR_STANDSTILL);
}
