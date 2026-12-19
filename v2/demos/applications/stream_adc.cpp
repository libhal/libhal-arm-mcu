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

// Samples an analog input without a break, switching between two blocks. Every
// tenth block, prints its lowest, highest and average level.

module;

#include <cinttypes>

module arm_mcu_demos;

import std;

import hal;
import hal.util;

void application()
{
  using namespace mp_units::si::unit_symbols;

  auto console = resources::console();
  auto adc = resources::stream_adc();

  // Static, so they don't fill the stack.
  static std::array<std::array<hal::u16, 1000>, 2> blocks{};
  hal::u32 given = 0;

  adc->rate(20 * kHz);
  hal::print<64>(*console,
                 "Stream ADC demo: %" PRIu32 " samples per second\n",
                 adc->rate().numerical_value_in(Hz));

  // Never returns an empty block, so this goes on forever. One block fills
  // while the lambda works on the other.
  adc->read_blocks([&](std::span<hal::u16> p_filled) -> std::span<hal::u16> {
    if (not p_filled.empty() and ((given % 10U) == 0)) {
      auto const [lowest, highest] = std::ranges::minmax(p_filled);
      hal::u32 sum = 0;
      for (auto const sample : p_filled) {
        sum += sample;
      }
      auto const average = static_cast<hal::u32>(sum / p_filled.size());

      hal::print<96>(*console,
                     "low: 0x%04" PRIX16 "  high: 0x%04" PRIX16
                     "  average: 0x%04" PRIX32 "\n",
                     lowest,
                     highest,
                     average);
    }

    auto const block = std::span(blocks[given % blocks.size()]);
    given++;
    return block;
  });
}
