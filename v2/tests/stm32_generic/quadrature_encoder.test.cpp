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

// quadrature_counter only reads and writes its timer's registers, so it runs
// on the host over a fake register block. The tests play the hardware: they
// set the counter and call update() where the compare interrupt would come.

#include <array>
#include <cstdint>

#include <boost/ut.hpp>

import hal;
import hal.arm_mcu;

namespace {
/// A timer's registers in RAM, with a quadrature counter over them
struct fake_timer
{
  fake_timer()
    : counter(registers.data())
  {
    counter.start();
  }

  /// TIMx_DIER
  hal::u32& interrupt_enable()
  {
    return registers[3];
  }

  /// TIMx_SR
  hal::u32& status()
  {
    return registers[4];
  }

  /// TIMx_CNT
  hal::u32& cnt()
  {
    return registers[9];
  }

  /// TIMx_CCR3
  hal::u32& ccr3()
  {
    return registers[15];
  }

  /// TIMx_CCR4
  hal::u32& ccr4()
  {
    return registers[16];
  }

  /// Move the counter as the timer would, modulo 65,536
  void move(std::int64_t p_counts)
  {
    cnt() = static_cast<hal::u32>(static_cast<std::int64_t>(cnt()) + p_counts) &
            0xFFFFU;
  }

  std::array<hal::u32, 32> registers{};
  hal::stm32_generic::quadrature_counter counter;
};

void quadrature_encoder_test()
{
  using namespace boost::ut;

  "start counts from 0 with compares 16,384 above and below"_test = []() {
    // Setup + Exercise
    fake_timer timer;

    // Verify
    expect(that % 0 == timer.counter.count());
    expect(that % 0 == timer.cnt());
    expect(that % 16'384 == timer.ccr3());
    expect(that % 49'152 == timer.ccr4());
    expect(that % 0b1'1000 == (timer.interrupt_enable() & 0b1'1000U));
  };

  "counts between compares need no interrupt, in both directions"_test = []() {
    // Setup
    fake_timer timer;

    // Exercise
    timer.move(100);
    auto const up = timer.counter.count();
    timer.move(-200);
    auto const down = timer.counter.count();

    // Verify
    expect(that % 100 == up);
    expect(that % -100 == down);
  };

  "reaching a compare moves the checkpoint and both compares"_test = []() {
    // Setup
    fake_timer timer;
    timer.move(16'384);
    timer.status() = 0xFFFF'FFFFU;

    // Exercise
    timer.counter.update();

    // Verify
    expect(that % 16'384 == timer.counter.count());
    expect(that % 32'768 == timer.ccr3());
    expect(that % 0 == timer.ccr4());
    expect(that % 0 == (timer.status() & 0b1'1000U));
  };

  "jitter at a compare point interrupts once, and the count stays exact"_test =
    []() {
      // Setup
      fake_timer timer;
      timer.move(16'384);
      timer.counter.update();
      auto const ccr3 = timer.ccr3();
      auto const ccr4 = timer.ccr4();

      // Exercise: back and forth across where the compare was
      for (int i = 0; i < 5'000; i++) {
        timer.move(-3);
        timer.move(3);
      }
      timer.move(-3);

      // Verify: the compares are still 16,384 counts away
      expect(that % 16'381 == timer.counter.count());
      expect(that % ccr3 == timer.ccr3());
      expect(that % ccr4 == timer.ccr4());
    };

  "crossing a compare and back before update() is exact"_test = []() {
    // Setup
    fake_timer timer;
    timer.move(16'384);  // the compare raises its flag here
    timer.move(-400);    // and the shaft turns back before the interrupt

    // Exercise
    timer.counter.update();

    // Verify
    expect(that % 15'984 == timer.counter.count());
  };

  "long runs past 32 bits stay exact both ways"_test = []() {
    // Setup
    fake_timer timer;
    constexpr std::int64_t steps = 200'000;

    // Exercise: up 200,000 compares, then down 400,000
    for (std::int64_t i = 0; i < steps; i++) {
      timer.move(16'384);
      timer.counter.update();
    }
    auto const up = timer.counter.count();
    for (std::int64_t i = 0; i < (2 * steps); i++) {
      timer.move(-16'384);
      timer.counter.update();
    }
    auto const down = timer.counter.count();

    // Verify
    expect(that % (steps * 16'384) == up);
    expect(that % (-steps * 16'384) == down);
  };

  "up to 32,767 counts up or 32,768 down from the checkpoint is exact"_test =
    []() {
      // Setup
      fake_timer timer;

      // Exercise
      timer.move(32'767);
      auto const up = timer.counter.count();
      timer.move(-32'767 - 32'768);
      auto const down = timer.counter.count();

      // Verify
      expect(that % 32'767 == up);
      expect(that % -32'768 == down);
    };
}
}  // namespace

int main()
{
  quadrature_encoder_test();
}
