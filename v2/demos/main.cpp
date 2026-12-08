// Copyright 2024 - 2025 Khalil Estell and the libhal contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <libexcept/allocator.hpp>

import std;
import arm_mcu_demos;
import hal;
import hal.util;

namespace {
/**
 * @brief Blink the status LED forever: two short blinks, then a pause
 *
 * Busy-waits on the steady clock, since interrupts may not work anymore. Waits
 * count clock ticks in tenths of a second, which takes one 32-bit division
 * instead of converting each duration to ticks.
 */
[[noreturn]] void terminate_handler() noexcept
{
  // How long each step lasts, in tenths of a second. The LED turns on for the
  // first step and toggles at each one after it.
  constexpr std::array<hal::u32, 4> step_tenths = { 1, 1, 1, 10 };

  auto led = resources::status_led();
  auto clock = resources::clock();
  hal::u64 const tenth_of_a_second =
    clock->frequency().numerical_value_in(hal::hertz::unit) / 10;

  bool on = true;
  while (true) {
    for (auto const tenths : step_tenths) {
      led->level(on);
      on = not on;
      auto const start = clock->uptime();
      auto const ticks = tenths * tenth_of_a_second;
      while ((clock->uptime() - start) < ticks) {
      }
    }
  }
}
}  // namespace

int main()
{
  // Set first, so that a failure while initializing the platform blinks too
  std::set_terminate(terminate_handler);
  initialize_platform();
  application();
  std::terminate();
}

void* operator new(std::size_t)
{
  std::terminate();
}

void* operator new[](std::size_t)
{
  std::terminate();
}

void* operator new(unsigned int, std::align_val_t)
{
  std::terminate();
}

void operator delete(void*) noexcept
{
}

void operator delete[](void*) noexcept
{
}

void operator delete(void*, std::size_t) noexcept
{
}

void operator delete[](void*, std::size_t) noexcept
{
}

void operator delete[](void*, std::align_val_t) noexcept
{
}

void operator delete(void*, std::align_val_t) noexcept
{
}

// libexcept gets the memory for each thrown exception from this overload.
// There is no heap, so exceptions live in two static slots: one for the
// exception in flight, one for an exception thrown while it is alive. 64 bytes
// holds libexcept's header and any hal::exception.
namespace {
struct exception_slot
{
  alignas(std::max_align_t) std::array<std::byte, 64> bytes;
};
std::array<exception_slot, 2> exception_slots{};
std::uint32_t exception_slots_used = 0;
}  // namespace

void* operator new(std::size_t p_size, std::align_val_t, except::allocation_tag)
{
  auto const free_slot = std::countr_one(exception_slots_used);
  if (p_size > sizeof(exception_slot) or
      free_slot >= static_cast<int>(exception_slots.size())) {
    std::terminate();
  }
  exception_slots_used |= 1U << free_slot;
  return exception_slots[free_slot].bytes.data();
}

void operator delete(void* p_pointer,
                     std::size_t,
                     std::align_val_t,
                     except::allocation_tag)
{
  auto const slot =
    static_cast<exception_slot*>(p_pointer) - exception_slots.data();
  exception_slots_used &= ~(1U << slot);
}
