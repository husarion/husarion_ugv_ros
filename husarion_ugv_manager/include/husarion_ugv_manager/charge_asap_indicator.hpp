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

#ifndef HUSARION_UGV_MANAGER_HUSARION_UGV_MANAGER_CHARGE_ASAP_INDICATOR_HPP_
#define HUSARION_UGV_MANAGER_HUSARION_UGV_MANAGER_CHARGE_ASAP_INDICATOR_HPP_

#include <cstdint>
#include <optional>

namespace husarion_ugv_manager
{

/**
 * @brief Tells the lights tree when the battery protection asks to charge.
 *
 * The tree then shows CRITICAL_BATTERY whatever the charge percentage says: the protection goes by
 * the voltage, and one battery warning that escalates reads better than a second one beside it. A
 * tripped protection counts too, so the warning does not drop at the trip. Stale data stops it.
 * While the protection governs (fresh data, reactions on) it is the only source of
 * CRITICAL_BATTERY; otherwise the tree falls back to the percentage threshold. Reactions off
 * include robots that cannot detect charging, whose warning could never clear.
 */
class ChargeAsapIndicator
{
public:
  static constexpr std::uint8_t kStateChargeAsap = 2;
  static constexpr std::uint8_t kStateUvp = 3;
  static constexpr std::int64_t kStaleNs = 3'000'000'000;

  void SetProtection(
    const std::uint8_t state, const bool reactions_enabled, const std::int64_t now_ns)
  {
    state_ = state;
    reactions_enabled_ = reactions_enabled;
    received_ns_ = now_ns;
  }

  bool Governs(const std::int64_t now_ns) const
  {
    return received_ns_.has_value() && now_ns - received_ns_.value() <= kStaleNs &&
           reactions_enabled_;
  }

  bool Active(const std::int64_t now_ns) const
  {
    return Governs(now_ns) && (state_ == kStateChargeAsap || state_ == kStateUvp);
  }

private:
  std::uint8_t state_ = 0;
  bool reactions_enabled_ = false;
  std::optional<std::int64_t> received_ns_;
};

}  // namespace husarion_ugv_manager

#endif  // HUSARION_UGV_MANAGER_HUSARION_UGV_MANAGER_CHARGE_ASAP_INDICATOR_HPP_
