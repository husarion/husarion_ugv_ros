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

#include <gtest/gtest.h>

#include "husarion_ugv_hardware_interfaces/robot_system/flag_error_log_filter.hpp"

using husarion_ugv_hardware_interfaces::FlagErrorLogFilter;
using std::chrono::milliseconds;
using std::chrono::seconds;

class TestFlagErrorLogFilter : public testing::Test
{
protected:
  FlagErrorLogFilter filter_;
  const FlagErrorLogFilter::TimePoint start_{std::chrono::hours(1)};
};

TEST_F(TestFlagErrorLogFilter, NoFlagsLogsNothing)
{
  EXPECT_FALSE(filter_.ShouldLog("", start_));
  EXPECT_FALSE(filter_.ShouldLog("", start_ + seconds(120)));
}

TEST_F(TestFlagErrorLogFilter, UnchangedFlagsRepeatOncePerMinute)
{
  int logs = 0;
  for (auto t = milliseconds(0); t < seconds(180); t += milliseconds(50)) {
    logs += filter_.ShouldLog("emergency_stop", start_ + t) ? 1 : 0;
  }
  EXPECT_EQ(logs, 3);
}

TEST_F(TestFlagErrorLogFilter, ChangeIsLogged)
{
  EXPECT_TRUE(filter_.ShouldLog("emergency_stop", start_));
  EXPECT_TRUE(filter_.ShouldLog("emergency_stop overheat", start_ + seconds(2)));
  EXPECT_FALSE(filter_.ShouldLog("emergency_stop overheat", start_ + seconds(4)));
}

TEST_F(TestFlagErrorLogFilter, ClearingIsLoggedOnce)
{
  EXPECT_TRUE(filter_.ShouldLog("emergency_stop", start_));
  EXPECT_TRUE(filter_.ShouldLog("", start_ + seconds(2)));
  EXPECT_FALSE(filter_.ShouldLog("", start_ + seconds(4)));
  EXPECT_FALSE(filter_.ShouldLog("", start_ + seconds(120)));
}

TEST_F(TestFlagErrorLogFilter, QuickChangeIsLoggedLateNotLost)
{
  EXPECT_TRUE(filter_.ShouldLog("emergency_stop", start_));
  EXPECT_FALSE(filter_.ShouldLog("", start_ + milliseconds(50)));
  EXPECT_TRUE(filter_.ShouldLog("", start_ + seconds(1)));
}

TEST_F(TestFlagErrorLogFilter, ErrorRightAfterClearingIsLogged)
{
  EXPECT_TRUE(filter_.ShouldLog("emergency_stop", start_));
  EXPECT_TRUE(filter_.ShouldLog("", start_ + seconds(1)));
  EXPECT_TRUE(filter_.ShouldLog("overheat", start_ + milliseconds(1200)));
}

TEST_F(TestFlagErrorLogFilter, FlickeringFlagsAreRateLimited)
{
  int logs = 0;
  bool set = false;
  for (auto t = milliseconds(0); t < seconds(10); t += milliseconds(50)) {
    set = !set;
    logs += filter_.ShouldLog(set ? "motor_stall" : "", start_ + t) ? 1 : 0;
  }
  EXPECT_GT(logs, 1);
  EXPECT_LE(logs, 20);
}
