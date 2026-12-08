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

#include "gtest/gtest.h"

#include "husarion_ugv_manager/charge_asap_indicator.hpp"

using husarion_ugv_manager::ChargeAsapIndicator;

namespace
{
constexpr std::int64_t kMs = 1000000;
constexpr std::uint8_t kStateUnknown = 0;
constexpr std::uint8_t kStateOk = 1;
}  // namespace

TEST(TestChargeAsapIndicator, InactiveWithoutData)
{
  ChargeAsapIndicator indicator;
  EXPECT_FALSE(indicator.Active(0));
}

TEST(TestChargeAsapIndicator, ActiveOnlyWithReactionsEnabled)
{
  ChargeAsapIndicator indicator;
  indicator.SetProtection(ChargeAsapIndicator::kStateChargeAsap, false, 0);
  EXPECT_FALSE(indicator.Active(10 * kMs));

  indicator.SetProtection(ChargeAsapIndicator::kStateChargeAsap, true, 20 * kMs);
  EXPECT_TRUE(indicator.Active(30 * kMs));
}

TEST(TestChargeAsapIndicator, ActiveInChargeAsapAndUvp)
{
  ChargeAsapIndicator indicator;
  for (const auto state : {kStateUnknown, kStateOk}) {
    indicator.SetProtection(state, true, 0);
    EXPECT_FALSE(indicator.Active(10 * kMs));
  }
  for (const auto state : {ChargeAsapIndicator::kStateChargeAsap, ChargeAsapIndicator::kStateUvp}) {
    indicator.SetProtection(state, true, 0);
    EXPECT_TRUE(indicator.Active(10 * kMs));
  }
}

TEST(TestChargeAsapIndicator, ClearsWithTheProtection)
{
  ChargeAsapIndicator indicator;
  indicator.SetProtection(ChargeAsapIndicator::kStateChargeAsap, true, 0);
  EXPECT_TRUE(indicator.Active(0));
  indicator.SetProtection(kStateOk, true, 100 * kMs);
  EXPECT_FALSE(indicator.Active(200 * kMs));
}

TEST(TestChargeAsapIndicator, InactiveOnStaleData)
{
  ChargeAsapIndicator indicator;
  indicator.SetProtection(ChargeAsapIndicator::kStateChargeAsap, true, 0);
  EXPECT_TRUE(indicator.Active(3000 * kMs));
  EXPECT_FALSE(indicator.Active(3001 * kMs));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

TEST(TestChargeAsapIndicator, GovernsWithFreshDataAndReactions)
{
  ChargeAsapIndicator indicator;
  EXPECT_FALSE(indicator.Governs(0));

  indicator.SetProtection(kStateOk, true, 0);
  EXPECT_TRUE(indicator.Governs(10 * kMs));
  EXPECT_FALSE(indicator.Governs(ChargeAsapIndicator::kStaleNs + 1));

  indicator.SetProtection(kStateOk, false, 0);
  EXPECT_FALSE(indicator.Governs(10 * kMs));
}
