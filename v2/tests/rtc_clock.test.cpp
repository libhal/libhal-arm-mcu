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

#include <boost/ut.hpp>

import std;

import hal;
import hal.arm_mcu;

namespace {
/// What the RTC's registers show at one moment
struct snapshot
{
  hal::u32 count = 0;
  hal::u32 prescaler = 0;
};

hal::u64 ticks_at(snapshot const& p_snapshot)
{
  hal::stm32f1::rtc_registers registers{};
  registers.cnth = p_snapshot.count >> 16U;
  registers.cntl = p_snapshot.count & 0xFFFFU;
  registers.divl = p_snapshot.prescaler;
  return hal::stm32f1::read_rtc_ticks(registers);
}

void rtc_clock_test()
{
  using namespace boost::ut;

  "one count is 32768 ticks"_test = []() {
    // Exercise
    // 32766 is the prescaler's value in the first tick of a count
    auto const first = ticks_at({ .count = 0, .prescaler = 32'766 });
    auto const second = ticks_at({ .count = 0, .prescaler = 32'765 });
    auto const next_count = ticks_at({ .count = 1, .prescaler = 32'766 });

    // Verify
    expect(that % 0ULL == first);
    expect(that % 1ULL == second);
    expect(that % 32'768ULL == next_count);
  };

  "ticks go up by one when the prescaler starts over"_test = []() {
    // Setup
    // What an STM32F103 showed on seven ticks in a row. The counter changes one
    // tick after the prescaler starts over.
    constexpr std::array<snapshot, 7> ticks{ {
      { .count = 2, .prescaler = 2 },
      { .count = 2, .prescaler = 1 },
      { .count = 2, .prescaler = 0 },
      { .count = 2, .prescaler = 32'767 },
      { .count = 3, .prescaler = 32'766 },
      { .count = 3, .prescaler = 32'765 },
      { .count = 3, .prescaler = 32'764 },
    } };

    for (std::size_t index = 1; index < ticks.size(); index++) {
      // Exercise
      auto const before = ticks_at(ticks[index - 1]);
      auto const after = ticks_at(ticks[index]);

      // Verify
      expect(that % (before + 1) == after) << "at index" << index;
    }
  };

  "both halves of the counter are used"_test = []() {
    // Exercise
    auto const before = ticks_at({ .count = 0xFFFF, .prescaler = 32'767 });
    auto const after = ticks_at({ .count = 0x1'0000, .prescaler = 32'766 });
    auto const last = ticks_at({ .count = 0xFFFF'FFFF, .prescaler = 32'767 });

    // Verify
    expect(that % 0x8000'0000ULL == after);
    expect(that % (after - 1) == before);
    expect(that % ((1ULL << 47U) - 1) == last);
  };

  "the RTC can be claimed"_test = []() {
    // Setup
    using hal::stm32f1::peripheral;
    bool const claimed_before = hal::stm32f1::is_claimed(peripheral::rtc);

    // Exercise
    hal::stm32f1::claim(peripheral::rtc);
    bool const claimed_during = hal::stm32f1::is_claimed(peripheral::rtc);
    hal::stm32f1::release(peripheral::rtc);

    // Verify
    expect(not claimed_before);
    expect(claimed_during);
    expect(not hal::stm32f1::is_claimed(peripheral::rtc));
  };
}
}  // namespace

int main()
{
  rtc_clock_test();
}
