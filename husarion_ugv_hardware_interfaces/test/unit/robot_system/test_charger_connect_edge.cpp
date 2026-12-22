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

#include <cstdint>

#include <gtest/gtest.h>

#include "husarion_ugv_hardware_interfaces/robot_system/charger_connect_edge.hpp"

#include "utils/allocation_counter.hpp"

using husarion_ugv_hardware_interfaces::ChargerConnectEdge;

class TestChargerConnectEdge : public testing::Test
{
protected:
  static constexpr std::int64_t kMs = 1000000;
  static constexpr std::int64_t kDebounce = 200 * kMs;
  // Far from zero, so a time before it is still positive.
  static constexpr std::int64_t kStart = 1000000 * kMs;

  // Updates every millisecond from `from` to `to`, both included, and counts the plug-ins.
  int UpdateRange(const std::int64_t from, const std::int64_t to)
  {
    int count = 0;
    for (auto t = from; t <= to; t += kMs) {
      count += edge_.Update(t) ? 1 : 0;
    }
    return count;
  }

  ChargerConnectEdge edge_{kDebounce};
};

TEST_F(TestChargerConnectEdge, UnknownLineNeverReports)
{
  EXPECT_EQ(UpdateRange(kStart, kStart + 1000 * kMs), 0);
  EXPECT_FALSE(edge_.Armed());
}

TEST_F(TestChargerConnectEdge, PlugInAfterStableUnpluggedReportsOnce)
{
  edge_.Store(false, kStart);
  EXPECT_EQ(UpdateRange(kStart, kStart + kDebounce), 0);
  EXPECT_TRUE(edge_.Armed());

  const auto plug = kStart + 500 * kMs;
  edge_.Store(true, plug);
  EXPECT_FALSE(edge_.Update(plug + kDebounce - 1));
  EXPECT_TRUE(edge_.Update(plug + kDebounce));
  EXPECT_FALSE(edge_.Armed());
  EXPECT_EQ(UpdateRange(plug + kDebounce, plug + 5000 * kMs), 0);
}

TEST_F(TestChargerConnectEdge, UnpluggedShorterThanDebounceDoesNotArm)
{
  edge_.Store(false, kStart);
  EXPECT_EQ(UpdateRange(kStart, kStart + kDebounce - kMs), 0);
  EXPECT_FALSE(edge_.Armed());
  edge_.Store(true, kStart + kDebounce - kMs);
  EXPECT_EQ(UpdateRange(kStart + kDebounce, kStart + 2000 * kMs), 0);
}

TEST_F(TestChargerConnectEdge, ActiveAtStartupIsNotAPlugIn)
{
  edge_.Store(true, kStart);
  EXPECT_EQ(UpdateRange(kStart, kStart + 2000 * kMs), 0);

  const auto unplug = kStart + 2000 * kMs;
  edge_.Store(false, unplug);
  EXPECT_EQ(UpdateRange(unplug, unplug + kDebounce), 0);
  const auto plug = unplug + kDebounce + 100 * kMs;
  edge_.Store(true, plug);
  EXPECT_EQ(UpdateRange(plug, plug + 2000 * kMs), 1);
}

TEST_F(TestChargerConnectEdge, BouncesEndingActiveReportOnceAfterTheLastBounce)
{
  edge_.Store(false, kStart);
  EXPECT_EQ(UpdateRange(kStart, kStart + kDebounce), 0);

  auto t = kStart + kDebounce + kMs;
  bool active = true;
  for (int i = 0; i < 11; ++i, t += 5 * kMs, active = !active) {
    edge_.Store(active, t);
    EXPECT_EQ(UpdateRange(t, t + 4 * kMs), 0);
  }
  const auto last_change = t - 5 * kMs;
  EXPECT_FALSE(edge_.Update(last_change + kDebounce - 1));
  EXPECT_TRUE(edge_.Update(last_change + kDebounce));
}

TEST_F(TestChargerConnectEdge, BouncesEndingInactiveNeverReport)
{
  edge_.Store(false, kStart);
  EXPECT_EQ(UpdateRange(kStart, kStart + kDebounce), 0);

  auto t = kStart + kDebounce + kMs;
  bool active = true;
  for (int i = 0; i < 10; ++i, t += 5 * kMs, active = !active) {
    edge_.Store(active, t);
    EXPECT_EQ(UpdateRange(t, t + 4 * kMs), 0);
  }
  EXPECT_EQ(UpdateRange(t, t + 2000 * kMs), 0);
  EXPECT_TRUE(edge_.Armed());
}

TEST_F(TestChargerConnectEdge, ActiveShorterThanDebounceNeverReports)
{
  edge_.Store(false, kStart);
  EXPECT_EQ(UpdateRange(kStart, kStart + kDebounce), 0);
  const auto plug = kStart + kDebounce + kMs;
  edge_.Store(true, plug);
  edge_.Store(false, plug + kDebounce - kMs);
  EXPECT_EQ(UpdateRange(plug, plug + 2000 * kMs), 0);
}

TEST_F(TestChargerConnectEdge, EveryPlugInReports)
{
  edge_.Store(false, kStart);
  auto t = kStart;
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(UpdateRange(t, t + 500 * kMs), 0);
    t += 500 * kMs;
    edge_.Store(true, t);
    EXPECT_EQ(UpdateRange(t, t + 500 * kMs), 1);
    t += 500 * kMs;
    edge_.Store(false, t);
  }
}

TEST_F(TestChargerConnectEdge, ResetForgetsLineAndArmedState)
{
  edge_.Store(false, kStart);
  EXPECT_EQ(UpdateRange(kStart, kStart + kDebounce), 0);
  EXPECT_TRUE(edge_.Armed());

  edge_.Reset();
  EXPECT_FALSE(edge_.Armed());
  EXPECT_EQ(UpdateRange(kStart + kDebounce, kStart + 1000 * kMs), 0);

  edge_.Store(true, kStart + 1000 * kMs);
  EXPECT_EQ(UpdateRange(kStart + 1000 * kMs, kStart + 3000 * kMs), 0);
}

TEST_F(TestChargerConnectEdge, SeedDoesNotOverwriteAKnownLine)
{
  edge_.Store(false, kStart);
  edge_.Seed(true, kStart);
  EXPECT_EQ(UpdateRange(kStart, kStart + kDebounce), 0);
  EXPECT_TRUE(edge_.Armed());

  ChargerConnectEdge seeded{kDebounce};
  seeded.Seed(false, kStart);
  EXPECT_FALSE(seeded.Update(kStart + kDebounce));
  EXPECT_TRUE(seeded.Armed());
}

TEST_F(TestChargerConnectEdge, UpdateBeforeChangeTimeDoesNotReport)
{
  edge_.Store(false, kStart);
  EXPECT_EQ(UpdateRange(kStart, kStart + kDebounce), 0);
  edge_.Store(true, kStart + 1000 * kMs);
  EXPECT_FALSE(edge_.Update(kStart + 500 * kMs));
  EXPECT_TRUE(edge_.Armed());
}

TEST_F(TestChargerConnectEdge, StoreAndUpdateDoNotAllocate)
{
  // Update() runs in the control loop and Store() on the RT GPIO monitor thread.
  const auto allocations = husarion_ugv_hardware_interfaces_test::CountAllocations([this] {
    edge_.Store(false, kStart);
    edge_.Update(kStart + kDebounce);
    edge_.Store(true, kStart + kDebounce);
    edge_.Update(kStart + 2 * kDebounce);
  });
  EXPECT_EQ(0U, allocations);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
