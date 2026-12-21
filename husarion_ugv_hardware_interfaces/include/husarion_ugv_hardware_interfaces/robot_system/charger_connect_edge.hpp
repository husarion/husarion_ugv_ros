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

#ifndef HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_ROBOT_SYSTEM_CHARGER_CONNECT_EDGE_HPP_
#define HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_ROBOT_SYSTEM_CHARGER_CONNECT_EDGE_HPP_

#include <atomic>
#include <cstdint>

namespace husarion_ugv_hardware_interfaces
{

/**
 * @brief Tells when a wired charger was plugged in, from the CHRG_SENSE line.
 *
 * Store() records each value of the line with the time it changed. Update() reports a plug-in
 * once the line has been active for the debounce period after it had been inactive for that long.
 * A line already active at startup is not a plug-in: it first has to be seen inactive. A line
 * that is not known yet changes nothing. Only stable values count, so contact bounce never
 * reports, and a bounce that ends active reports once, the debounce period after the last change.
 *
 * Store() runs on the GPIO monitor thread and Update() on the control loop. The value and its time
 * share one atomic word, so Update() never pairs a new value with an old time.
 */
class ChargerConnectEdge
{
public:
  static constexpr std::int64_t kDefaultDebounceNs = 200'000'000;

  explicit ChargerConnectEdge(const std::int64_t debounce_ns = kDefaultDebounceNs)
  : debounce_ns_(debounce_ns)
  {
  }

  void Store(const bool active, const std::int64_t change_ns);

  // Store() unless the line is known already, so a value read at startup never overwrites a newer
  // one from the GPIO monitor.
  void Seed(const bool active, const std::int64_t change_ns);

  // True once per plug-in.
  bool Update(const std::int64_t now_ns);

  // Forgets the line and the armed state, for a reconfigure.
  void Reset();

  bool Armed() const { return armed_.load(); }

private:
  static constexpr std::uint64_t kKnownBit = 1;
  static constexpr std::uint64_t kActiveBit = 2;
  static constexpr int kTimeShift = 2;

  static std::uint64_t Pack(const bool active, const std::int64_t change_ns);

  static_assert(std::atomic<std::uint64_t>::is_always_lock_free);

  const std::int64_t debounce_ns_;
  // 0 while the line is not known; otherwise the known and active bits and the change time.
  std::atomic<std::uint64_t> sample_{0};
  std::atomic_bool armed_{false};
};

}  // namespace husarion_ugv_hardware_interfaces

#endif  // HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_ROBOT_SYSTEM_CHARGER_CONNECT_EDGE_HPP_
