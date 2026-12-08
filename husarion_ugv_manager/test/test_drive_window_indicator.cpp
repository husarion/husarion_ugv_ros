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

#include <cmath>
#include <cstdint>
#include <limits>

#include "gtest/gtest.h"

#include "husarion_ugv_manager/drive_window_indicator.hpp"

using husarion_ugv_manager::DriveWindowIndicator;

namespace
{
constexpr std::int64_t kS = 1000000000;
constexpr std::uint8_t kStateOk = 1;
constexpr std::uint8_t kStateChargeAsap = 2;
constexpr std::uint8_t kModeShutdown = 1;

class TestDriveWindowIndicator : public testing::Test
{
protected:
  void Uvp(const float window_s = 60.0f, const std::uint32_t trip_id = 1)
  {
    indicator_.SetProtection(
      DriveWindowIndicator::kStateUvp, DriveWindowIndicator::kModeStop, true, window_s, trip_id);
  }

  // Latched by the guard at the trip, then released by the user at now_ns.
  void LatchAndRelease(const std::int64_t now_ns)
  {
    indicator_.SetEStop(true, now_ns);
    indicator_.SetEStop(false, now_ns);
  }

  DriveWindowIndicator indicator_;
};
}  // namespace

TEST_F(TestDriveWindowIndicator, NothingWithoutData) { EXPECT_FALSE(indicator_.Update(0)); }

TEST_F(TestDriveWindowIndicator, StartsOnReleaseInUvp)
{
  Uvp(60.0f);
  LatchAndRelease(10 * kS);
  const auto command = indicator_.Update(10 * kS);
  ASSERT_TRUE(command.has_value());
  EXPECT_TRUE(command->show);
  EXPECT_DOUBLE_EQ(60.0, command->remaining_s);
  EXPECT_DOUBLE_EQ(60.0, command->total_s);

  // Sent once.
  EXPECT_FALSE(indicator_.Update(11 * kS));
}

TEST_F(TestDriveWindowIndicator, RemainingCountsFromRelease)
{
  Uvp(60.0f);
  LatchAndRelease(10 * kS);
  const auto command = indicator_.Update(25 * kS);
  ASSERT_TRUE(command.has_value());
  EXPECT_DOUBLE_EQ(45.0, command->remaining_s);
  EXPECT_DOUBLE_EQ(60.0, command->total_s);
}

TEST_F(TestDriveWindowIndicator, NoStartWithoutUvp)
{
  for (const auto state : {kStateOk, kStateChargeAsap}) {
    indicator_.SetProtection(state, DriveWindowIndicator::kModeStop, true, 60.0f, 1);
    LatchAndRelease(0);
    EXPECT_FALSE(indicator_.Update(0));
  }
}

TEST_F(TestDriveWindowIndicator, NoStartWithReactionsDisabled)
{
  indicator_.SetProtection(
    DriveWindowIndicator::kStateUvp, DriveWindowIndicator::kModeStop, false, 60.0f, 1);
  LatchAndRelease(0);
  EXPECT_FALSE(indicator_.Update(0));
}

TEST_F(TestDriveWindowIndicator, NoStartInShutdownMode)
{
  indicator_.SetProtection(DriveWindowIndicator::kStateUvp, kModeShutdown, true, 60.0f, 1);
  LatchAndRelease(0);
  EXPECT_FALSE(indicator_.Update(0));
}

TEST_F(TestDriveWindowIndicator, NoStartWithoutRelease)
{
  Uvp();
  // The first e-stop state seen is released: no edge, as after a lights manager restart.
  indicator_.SetEStop(false, 0);
  EXPECT_FALSE(indicator_.Update(0));
  indicator_.SetEStop(true, kS);
  EXPECT_FALSE(indicator_.Update(kS));
}

TEST_F(TestDriveWindowIndicator, StopsOnRelatch)
{
  Uvp();
  LatchAndRelease(0);
  ASSERT_TRUE(indicator_.Update(0));
  indicator_.SetEStop(true, 5 * kS);
  const auto command = indicator_.Update(5 * kS);
  ASSERT_TRUE(command.has_value());
  EXPECT_FALSE(command->show);
  EXPECT_FALSE(indicator_.Update(6 * kS));
}

TEST_F(TestDriveWindowIndicator, ReleaseInsideOpenWindowKeepsItsEnd)
{
  Uvp(60.0f);
  LatchAndRelease(0);
  ASSERT_TRUE(indicator_.Update(0));
  indicator_.SetEStop(true, 10 * kS);
  ASSERT_TRUE(indicator_.Update(10 * kS));
  indicator_.SetEStop(false, 20 * kS);
  const auto command = indicator_.Update(20 * kS);
  ASSERT_TRUE(command.has_value());
  EXPECT_TRUE(command->show);
  EXPECT_DOUBLE_EQ(40.0, command->remaining_s);
  EXPECT_DOUBLE_EQ(60.0, command->total_s);
}

TEST_F(TestDriveWindowIndicator, NewWindowAfterTheEnd)
{
  Uvp(60.0f);
  LatchAndRelease(0);
  ASSERT_TRUE(indicator_.Update(0));
  // The window ends before the latched e-stop arrives.
  const auto end = indicator_.Update(60 * kS);
  ASSERT_TRUE(end.has_value());
  EXPECT_FALSE(end->show);

  LatchAndRelease(70 * kS);
  const auto command = indicator_.Update(70 * kS);
  ASSERT_TRUE(command.has_value());
  EXPECT_TRUE(command->show);
  EXPECT_DOUBLE_EQ(60.0, command->remaining_s);
}

TEST_F(TestDriveWindowIndicator, StopsWhenUvpClears)
{
  Uvp();
  LatchAndRelease(0);
  ASSERT_TRUE(indicator_.Update(0));
  indicator_.SetProtection(kStateOk, DriveWindowIndicator::kModeStop, true, 60.0f, 1);
  const auto command = indicator_.Update(kS);
  ASSERT_TRUE(command.has_value());
  EXPECT_FALSE(command->show);

  // Back in UVP: no window until the next release.
  Uvp();
  EXPECT_FALSE(indicator_.Update(2 * kS));
}

TEST_F(TestDriveWindowIndicator, StopsWhenReactionsTurnOff)
{
  Uvp();
  LatchAndRelease(0);
  ASSERT_TRUE(indicator_.Update(0));
  indicator_.SetProtection(
    DriveWindowIndicator::kStateUvp, DriveWindowIndicator::kModeStop, false, 60.0f, 1);
  const auto command = indicator_.Update(kS);
  ASSERT_TRUE(command.has_value());
  EXPECT_FALSE(command->show);
}

TEST_F(TestDriveWindowIndicator, NewTripClosesTheWindow)
{
  Uvp(60.0f, 1);
  LatchAndRelease(0);
  ASSERT_TRUE(indicator_.Update(0));
  Uvp(60.0f, 2);
  const auto command = indicator_.Update(kS);
  ASSERT_TRUE(command.has_value());
  EXPECT_FALSE(command->show);
}

TEST_F(TestDriveWindowIndicator, ClampsDriveWindow)
{
  EXPECT_DOUBLE_EQ(120.0, DriveWindowIndicator::ClampDriveWindow(0.0f));
  EXPECT_DOUBLE_EQ(120.0, DriveWindowIndicator::ClampDriveWindow(-5.0f));
  EXPECT_DOUBLE_EQ(120.0, DriveWindowIndicator::ClampDriveWindow(std::nanf("")));
  EXPECT_DOUBLE_EQ(
    120.0, DriveWindowIndicator::ClampDriveWindow(std::numeric_limits<float>::infinity()));
  EXPECT_DOUBLE_EQ(300.0, DriveWindowIndicator::ClampDriveWindow(1000.0f));
  EXPECT_DOUBLE_EQ(10.0, DriveWindowIndicator::ClampDriveWindow(10.0f));
  EXPECT_DOUBLE_EQ(300.0, DriveWindowIndicator::ClampDriveWindow(300.0f));
}

TEST_F(TestDriveWindowIndicator, UsesClampedWindow)
{
  Uvp(1000.0f);
  LatchAndRelease(0);
  const auto command = indicator_.Update(0);
  ASSERT_TRUE(command.has_value());
  EXPECT_DOUBLE_EQ(300.0, command->remaining_s);
  EXPECT_DOUBLE_EQ(300.0, command->total_s);
  EXPECT_TRUE(indicator_.Update(300 * kS));
}

TEST_F(TestDriveWindowIndicator, ResendsAFailedCommand)
{
  Uvp();
  LatchAndRelease(0);
  const auto start = indicator_.Update(0);
  ASSERT_TRUE(start.has_value());
  indicator_.Resend(start.value(), 0);
  EXPECT_FALSE(indicator_.Update(kS / 2));
  const auto again = indicator_.Update(kS);
  ASSERT_TRUE(again.has_value());
  EXPECT_TRUE(again->show);
  EXPECT_DOUBLE_EQ(59.0, again->remaining_s);

  // A failed start answered after the stop went out does not undo the stop.
  indicator_.SetEStop(true, 2 * kS);
  const auto stop = indicator_.Update(2 * kS);
  ASSERT_TRUE(stop.has_value());
  indicator_.Resend(start.value(), 2 * kS);
  EXPECT_FALSE(indicator_.Update(4 * kS));
}

TEST_F(TestDriveWindowIndicator, ANewWindowIsSentWhileTheOldOneShows)
{
  Uvp(60.0f);
  LatchAndRelease(0);
  const auto first = indicator_.Update(0);
  ASSERT_TRUE(first.has_value());
  indicator_.Acknowledge(first.value());

  // The lights service was away from before the end of the window until after a new release.
  LatchAndRelease(70 * kS);
  const auto second = indicator_.Update(70 * kS);
  ASSERT_TRUE(second.has_value());
  EXPECT_TRUE(second->show);
  EXPECT_DOUBLE_EQ(60.0, second->remaining_s);
}

TEST_F(TestDriveWindowIndicator, AFailedShowThatIsNoLongerWantedSendsNothing)
{
  Uvp();
  LatchAndRelease(0);
  const auto start = indicator_.Update(0);
  ASSERT_TRUE(start.has_value());
  indicator_.Resend(start.value(), 0);
  EXPECT_FALSE(indicator_.CountdownAccepted());

  indicator_.SetEStop(true, kS / 2);
  EXPECT_FALSE(indicator_.Update(2 * kS));
}

TEST_F(TestDriveWindowIndicator, AnOlderClearIsNotTheLatest)
{
  Uvp(60.0f);
  LatchAndRelease(0);
  const auto start = indicator_.Update(0);
  ASSERT_TRUE(start.has_value());
  indicator_.Acknowledge(start.value());
  indicator_.SetEStop(true, kS);
  const auto clear = indicator_.Update(kS);
  ASSERT_TRUE(clear.has_value());
  ASSERT_FALSE(clear->show);
  indicator_.SetEStop(false, 2 * kS);
  const auto show = indicator_.Update(2 * kS);
  ASSERT_TRUE(show.has_value());
  EXPECT_TRUE(show->show);

  EXPECT_FALSE(indicator_.IsLatest(clear.value()));
  EXPECT_TRUE(indicator_.IsLatest(show.value()));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
