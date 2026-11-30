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

#ifndef HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_ROBOT_SYSTEM_SYSTEM_DIAGNOSTICS_STATE_HPP_
#define HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_ROBOT_SYSTEM_SYSTEM_DIAGNOSTICS_STATE_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <deque>
#include <utility>

namespace husarion_ugv_hardware_interfaces
{

// A torque change this driver asked the motor controllers for, until their fault flags confirm
// it. A torque disable raises the Roboteq emergency stop fault, which is not a fault then.
enum class TorqueRequest : std::uint8_t {
  NONE = 0,
  // A disable was written and the drivers do not report the emergency stop fault yet.
  DISABLE_PENDING,
  // The drivers report the emergency stop fault the disable caused.
  DISABLED,
  // An enable was written and the drivers still report the emergency stop fault.
  ENABLE_PENDING,
  // Like DISABLE_PENDING and DISABLED, for the latch a refused E-stop reset writes again.
  RELATCH_PENDING,
  RELATCHED,
};

// A torque request the flags do not confirm within this time did not take effect.
constexpr std::chrono::seconds kTorqueRequestTimeout{1};

/**
 * @brief The current torque request with a generation that every new request bumps, in one
 * atomic. The control loop ends a request with a compare-exchange on both, so it never ends a
 * request a service stored after the control loop read the old one.
 */
class TorqueRequestState
{
public:
  struct Snapshot
  {
    TorqueRequest request = TorqueRequest::NONE;
    std::uint64_t generation = 0;
  };

  Snapshot Load() const { return Unpack(packed_.load()); }
  TorqueRequest Get() const { return Load().request; }

  void Set(const TorqueRequest request)
  {
    auto old = packed_.load();
    while (!packed_.compare_exchange_weak(old, Pack({request, Unpack(old).generation + 1}))) {
    }
  }

  // Moves the request on within its generation. False when a new request replaced it meanwhile.
  bool Replace(const Snapshot & expected, const TorqueRequest next)
  {
    auto old = Pack(expected);
    return packed_.compare_exchange_strong(old, Pack({next, expected.generation}));
  }

  // Ends the request of this generation in whatever state it is now.
  void ClearGeneration(const std::uint64_t generation)
  {
    auto old = packed_.load();
    while (Unpack(old).generation == generation &&
           !packed_.compare_exchange_weak(old, Pack({TorqueRequest::NONE, generation}))) {
    }
  }

private:
  static std::uint64_t Pack(const Snapshot & snapshot)
  {
    return (snapshot.generation << 8) | static_cast<std::uint64_t>(snapshot.request);
  }
  static Snapshot Unpack(const std::uint64_t packed)
  {
    return {static_cast<TorqueRequest>(packed & 0xFF), packed >> 8};
  }

  std::atomic<std::uint64_t> packed_{0};
};

/**
 * @brief What the system diagnostics keep between two reports. The control loop writes the
 * atomics, the diagnostic thread alone uses the rest.
 */
struct SystemDiagnosticsState
{
  // Longest period between two read() calls since the last status report, in us.
  std::atomic<std::uint32_t> read_period_max_us{0};
  // Used by read() only. on_activate asks it to start a new period through the flag, because
  // lifecycle transitions may run on another thread.
  timespec last_read_ts{0, 0};
  std::atomic_bool restart_read_period{false};

  // Motor state PDO timeouts counted by the drivers, as reported last by the errors task and as
  // added to the history by the status task.
  std::uint32_t pdo_timeouts_reported = 0;
  std::uint32_t pdo_timeouts_in_history = 0;
  // New timeouts per status report over the last hour.
  std::deque<std::pair<std::chrono::steady_clock::time_point, std::uint32_t>> pdo_timeout_history;

  TorqueRequestState torque_request;
  // Steady clock time of the request, written before torque_request.
  std::atomic<std::int64_t> torque_request_ns{0};
};

}  // namespace husarion_ugv_hardware_interfaces

#endif  // HUSARION_UGV_HARDWARE_INTERFACES_HUSARION_UGV_HARDWARE_INTERFACES_ROBOT_SYSTEM_SYSTEM_DIAGNOSTICS_STATE_HPP_
