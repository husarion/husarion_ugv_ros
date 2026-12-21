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

#include "husarion_ugv_hardware_interfaces/robot_system/charger_connect_edge.hpp"

#include <cstdint>

namespace husarion_ugv_hardware_interfaces
{

std::uint64_t ChargerConnectEdge::Pack(const bool active, const std::int64_t change_ns)
{
  const auto time = static_cast<std::uint64_t>(change_ns < 0 ? 0 : change_ns);
  return (time << kTimeShift) | kKnownBit | (active ? kActiveBit : 0);
}

void ChargerConnectEdge::Store(const bool active, const std::int64_t change_ns)
{
  sample_.store(Pack(active, change_ns));
}

void ChargerConnectEdge::Seed(const bool active, const std::int64_t change_ns)
{
  std::uint64_t unknown = 0;
  sample_.compare_exchange_strong(unknown, Pack(active, change_ns));
}

bool ChargerConnectEdge::Update(const std::int64_t now_ns)
{
  const auto sample = sample_.load();
  if ((sample & kKnownBit) == 0) {
    return false;
  }

  const auto change_ns = static_cast<std::int64_t>(sample >> kTimeShift);
  if (now_ns - change_ns < debounce_ns_) {
    return false;
  }

  if ((sample & kActiveBit) == 0) {
    armed_.store(true);
    return false;
  }
  return armed_.exchange(false);
}

void ChargerConnectEdge::Reset()
{
  sample_.store(0);
  armed_.store(false);
}

}  // namespace husarion_ugv_hardware_interfaces
