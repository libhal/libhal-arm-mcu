// Copyright 2026 Khalil Estell and the libhal contributors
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

// The registers are plain memory here, so these check what is written to them.

#include <boost/ut.hpp>

import std;

import hal;
import hal.arm_mcu;

namespace {
// Indexes into the timer's registers
constexpr hal::usize control = 0;
constexpr hal::usize control_2 = 1;
constexpr hal::usize status = 4;
constexpr hal::usize event_generator = 5;
constexpr hal::usize counter = 9;
constexpr hal::usize prescaler = 10;
constexpr hal::usize auto_reload = 11;

void trigger_timer_test()
{
  using namespace boost::ut;

  "period_cycles() reports what period() set"_test = []() {
    // Setup
    std::array<hal::u32, 32> registers{};
    hal::stm32_generic::trigger_timer driver(registers.data());

    // Exercise
    driver.period({ .prescaler = 22, .reload = 65'455 });

    // Verify
    expect(that % 21U == registers[prescaler]);
    expect(that % 65'454U == registers[auto_reload]);
    expect(that % 1'440'010U == driver.period_cycles());
  };

  "reset() sends updates out on TRGO and generates one"_test = []() {
    // Setup
    std::array<hal::u32, 32> registers{};
    hal::stm32_generic::trigger_timer driver(registers.data());

    // Exercise
    driver.reset();

    // Verify
    expect(that % 0b010'0000U == registers[control_2]);
    expect(that % 1U == registers[event_generator]);
    expect(that % 0U == registers[control]);
  };

  "stop_after() stops once the counter is past the wait"_test = []() {
    // Setup
    std::array<hal::u32, 32> registers{};
    hal::stm32_generic::trigger_timer driver(registers.data());
    driver.start();
    auto const started = registers[control];
    registers[status] = 1;
    registers[counter] = 100;

    // Exercise
    driver.stop_after(100);

    // Verify
    expect(that % 1U == started);
    expect(that % 0U == registers[control]);
    expect(that % 0U == registers[status]);
  };

  "stop_after() doesn't wait for a timer that isn't counting"_test = []() {
    // Setup
    std::array<hal::u32, 32> registers{};
    hal::stm32_generic::trigger_timer driver(registers.data());

    // Exercise
    driver.stop_after(100);

    // Verify
    expect(that % 0U == registers[control]);
  };
}
}  // namespace

int main()
{
  trigger_timer_test();
}
