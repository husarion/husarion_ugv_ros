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

#ifndef HUSARION_UGV_HARDWARE_INTERFACES_TEST_UTILS_ALLOCATION_COUNTER_HPP_
#define HUSARION_UGV_HARDWARE_INTERFACES_TEST_UTILS_ALLOCATION_COUNTER_HPP_

#include <cstddef>
#include <cstdlib>
#include <new>

// Replaces the global operator new of the whole test binary: include it in one source file only.

namespace husarion_ugv_hardware_interfaces_test
{

inline thread_local bool count_allocations = false;
inline thread_local std::size_t allocation_count = 0;

// Counts heap allocations made by the calling thread only, so executor threads do not interfere.
template <typename Function>
std::size_t CountAllocations(Function && function)
{
  allocation_count = 0;
  count_allocations = true;
  function();
  count_allocations = false;
  return allocation_count;
}

}  // namespace husarion_ugv_hardware_interfaces_test

// noinline: once inlined into std::allocator or rclcpp, GCC pairs malloc()/free() with the other
// side's operator new/delete and warns -Wmismatched-new-delete.
[[gnu::noinline]] void * operator new(std::size_t size)
{
  if (husarion_ugv_hardware_interfaces_test::count_allocations) {
    ++husarion_ugv_hardware_interfaces_test::allocation_count;
  }
  if (void * ptr = std::malloc(size == 0 ? 1 : size)) {
    return ptr;
  }
  throw std::bad_alloc();
}

[[gnu::noinline]] void operator delete(void * ptr) noexcept { std::free(ptr); }
[[gnu::noinline]] void operator delete(void * ptr, std::size_t) noexcept { std::free(ptr); }

#endif  // HUSARION_UGV_HARDWARE_INTERFACES_TEST_UTILS_ALLOCATION_COUNTER_HPP_
