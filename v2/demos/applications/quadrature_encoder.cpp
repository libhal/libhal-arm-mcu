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

// Prints a quadrature encoder's count and angle whenever they change. Turn the
// shaft both ways: the count goes up one way and down the other, and keeps
// counting past any number of turns.

module;

#include <chrono>
#include <cinttypes>
#include <cstdint>

module arm_mcu_demos;

import hal;
import hal.util;

void application()
{
  using namespace std::chrono_literals;

  auto console = resources::console();
  auto encoder = resources::quadrature_encoder();
  auto const scale = encoder->scale();

  hal::write(*console, "Quadrature encoder demo\n");
  hal::print<64>(*console,
                 "%" PRIu32 " counts per %" PRIu32 " turn(s)\n",
                 scale.counts,
                 scale.revolutions);

  // The angle in thousandths of a turn, in integers: the console has no float
  // formatting, and the count stays exact however far it turns.
  std::int64_t last = -1;
  while (true) {
    auto const counts = encoder->read();
    if (counts != last) {
      auto const milliturns =
        (counts * 1'000 * scale.revolutions) / scale.counts;
      hal::print<64>(*console,
                     "count: %" PRIi64 ", angle: %" PRIi64 " / 1000 turns\n",
                     counts,
                     milliturns);
      last = counts;
    }
    hal::sleep_for(50ms);
  }
}
