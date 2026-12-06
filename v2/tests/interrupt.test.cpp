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
import hal.arm_mcu.cortex_m;

int main()
{
  using namespace boost::ut;
  using namespace hal::cortex_m;

  "fixed-priority and reserved exceptions are ignored"_test = []() {
    // These calls must not touch hardware registers, so they run on the host.
    for (auto const exception : { irq::top_of_stack,
                                  irq::reset,
                                  irq::non_maskable_interrupt,
                                  irq::hard_fault,
                                  irq::reserve7,
                                  irq::reserve12 }) {
      // Exercise
      interrupt_priority(exception, { .priority = 0x50 });

      // Verify
      expect(interrupt_priority(exception) == 0_u);
    }
  };

  "out-of-range peripheral IRQs are ignored"_test = []() {
    for (auto const number : std::array<irq_t, 3>{ -32, 240, 1024 }) {
      // Exercise
      interrupt_priority(number, { .priority = 0x50 });

      // Verify
      expect(interrupt_priority(number) == 0_u);
    }
  };
}
