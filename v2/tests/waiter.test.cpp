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

import std;

import hal;
import hal.util;
import hal.arm_mcu;

#include <boost/ut.hpp>

namespace {
/// A clock, 1 MHz unless set, that only moves when a test or the fake timer
/// moves it
class fake_clock final : public hal::steady_clock
{
public:
  hal::u64 ticks = 0;
  hal::u32 frequency_hz = 1'000'000;
  /// Runs each time the clock is read, if set
  std::function<void()> on_read;

  void advance(hal::time_duration p_duration)
  {
    ticks += static_cast<hal::u64>(
      std::chrono::ceil<std::chrono::microseconds>(p_duration).count());
  }

private:
  hal::hertz driver_frequency() override
  {
    return frequency_hz * hal::hertz::unit;
  }

  hal::u64 driver_uptime() override
  {
    if (on_read) {
      on_read();
    }
    return ticks;
  }
};

/// A timer that runs out as soon as it's scheduled, and moves the clock by the
/// time that it would have taken. WFI does nothing on the host, so a wait that
/// isn't over would never end.
class fake_timer final : public hal::timed_interrupt
{
public:
  explicit fake_timer(fake_clock& p_clock)
    : m_clock(&p_clock)
  {
  }

  /// Every delay passed to schedule(), in order
  std::vector<hal::time_duration> delays;
  /// Runs in schedule() instead of running out, if set
  std::function<void()> on_schedule;
  /// The clock doesn't move while the timer runs, like one that stops while
  /// the CPU sleeps
  bool clock_stops = false;

private:
  bool driver_scheduled() override
  {
    return m_scheduled;
  }

  void driver_schedule(hal::time_duration p_delay, hal::timer_mode) override
  {
    delays.push_back(p_delay);
    if (on_schedule) {
      m_scheduled = true;
      on_schedule();
      return;
    }
    if (not clock_stops) {
      m_clock->advance(p_delay);
    }
    m_callback->callback();
  }

  void driver_cancel() noexcept override
  {
    // The interrupt of a timer that is still running can already be pending
    if (std::exchange(m_scheduled, false)) {
      m_callback->callback();
    }
  }

  void driver_on_expire(hal::timed_callback& p_callback) override
  {
    m_callback = &p_callback;
  }

  void driver_clear_expire() noexcept override
  {
    m_callback = nullptr;
  }

  fake_clock* m_clock;
  hal::timed_callback* m_callback = nullptr;
  bool m_scheduled = false;
};
}  // namespace

int main()
{
  using namespace boost::ut;
  using namespace std::chrono_literals;
  using delays = std::vector<hal::time_duration>;

  // A wait lasts one tick of the clock (1 us) longer than asked, because it can
  // start part-way through a tick.

  "block_for() ends with a notification or when time runs out"_test = []() {
    // Setup
    fake_clock clock;
    fake_timer timer(clock);
    hal::cortex_m::wfi_waiter waiter(timer, clock);

    // Exercise
    waiter.notify();
    bool const latched = waiter.block_for(10ms);
    bool const timed_out = not waiter.block_for(20ms);
    timer.on_schedule = [&waiter]() { waiter.notify(); };
    bool const notified = waiter.block_for(30ms);

    // Verify
    expect(latched);
    expect(timed_out);
    expect(notified);
    expect(timer.delays == delays{ 20'001us, 30'001us });
  };

  "block_for() only checks for a notification if time is zero"_test = []() {
    // Setup
    fake_clock clock;
    fake_timer timer(clock);
    hal::cortex_m::wfi_waiter waiter(timer, clock);

    // Exercise
    bool const zero = waiter.block_for(0ms);
    bool const negative = waiter.block_for(-1ms);
    waiter.notify();
    bool const notified = waiter.block_for(0ms);

    // Verify
    expect(not zero);
    expect(not negative);
    expect(notified);
    expect(timer.delays.empty());
  };

  "now() stays accurate at any frequency and uptime"_test = []() {
    for (hal::u32 const frequency :
         { 1U, 3U, 32'768U, 72'000'000U, 480'000'000U, 4'294'967'295U }) {
      // Setup
      fake_clock clock;
      clock.frequency_hz = frequency;
      fake_timer timer(clock);
      hal::cortex_m::wfi_waiter waiter(timer, clock);

      for (hal::u64 const seconds : { 0U, 1U, 59U, 86'400U, 1'000'000'000U }) {
        for (hal::u32 const rest : { 0U, frequency / 3U, frequency - 1U }) {
          // Exercise
          clock.ticks = (seconds * frequency) + rest;
          auto const time = waiter.now().time_since_epoch();

          // Verify
          // This rounds up, and now() may be up to 2 ns short of the exact time
          auto const expected = hal::duration_from_cycles(
            frequency * hal::hertz::unit, clock.ticks);
          expect(time <= expected and time >= expected - 3ns);
        }
      }
    }
  };

  "a wait is never short with a clock whose tick isn't a whole number"_test =
    []() {
      // Setup
      fake_clock clock;
      clock.frequency_hz = 72'000'000;
      fake_timer timer(clock);
      hal::cortex_m::wfi_waiter waiter(timer, clock);

      for (hal::u32 i = 0; i < 1'000; i++) {
        // Exercise
        timer.delays.clear();
        clock.ticks += 86'400ULL * 72'000'000U;
        auto const time = std::chrono::nanoseconds(1 + (i * 7));
        bool const notified = waiter.block_for(time);

        // Verify
        // At least a tick (13.9 ns) longer than asked, but not much more
        expect(not notified);
        expect(timer.delays.size() == 1U);
        expect(timer.delays.front() >= time + 14ns);
        expect(timer.delays.front() <= time + 16ns);
      }
    };

  "notifications don't move a deadline"_test = []() {
    // Setup
    fake_clock clock;
    fake_timer timer(clock);
    hal::cortex_m::wfi_waiter waiter(timer, clock);
    auto const deadline = waiter.now() + 10ms;

    // Exercise
    clock.advance(4ms);
    waiter.notify();
    bool const first = waiter.block_until(deadline);
    clock.advance(5ms);
    waiter.notify();
    bool const second = waiter.block_until(deadline);
    bool const third = waiter.block_until(deadline);

    // Verify
    expect(first);
    expect(second);
    expect(not third);
    expect(timer.delays == delays{ 1'001us });
  };

  "a latched notification counts after the deadline"_test = []() {
    // Setup
    fake_clock clock;
    fake_timer timer(clock);
    hal::cortex_m::wfi_waiter waiter(timer, clock);
    auto const deadline = waiter.now() + 10ms;
    clock.advance(15ms);

    // Exercise
    waiter.notify();
    bool const first = waiter.block_until(deadline);
    bool const second = waiter.block_until(deadline);

    // Verify
    expect(first);
    expect(not second);
    expect(timer.delays.empty());
  };

  "a notification during a late call waits for the next one"_test = []() {
    // Setup
    fake_clock clock;
    fake_timer timer(clock);
    hal::cortex_m::wfi_waiter waiter(timer, clock);
    auto const deadline = waiter.now() + 10ms;
    clock.advance(15ms);
    clock.on_read = [&waiter]() { waiter.notify(); };

    // Exercise
    bool const first = waiter.block_until(deadline);
    bool const second = waiter.block_until(deadline);

    // Verify
    expect(not first);
    expect(second);
  };

  "other waits count toward a deadline"_test = []() {
    // Setup
    fake_clock clock;
    fake_timer timer(clock);
    hal::cortex_m::wfi_waiter waiter(timer, clock);
    auto const deadline = waiter.now() + 10ms;

    // Exercise
    waiter.sleep_for(3ms);
    bool const other = waiter.block_for(2ms);
    bool const notified = waiter.block_until(deadline);

    // Verify
    expect(not other);
    expect(not notified);
    expect(timer.delays == delays{ 3'001us, 2'001us, 4'999us });
    expect(that % 10'001U == clock.ticks);
  };

  "sleep_for() keeps notifications for later"_test = []() {
    // Setup
    fake_clock clock;
    fake_timer timer(clock);
    hal::cortex_m::wfi_waiter waiter(timer, clock);

    // Exercise
    waiter.notify();
    waiter.sleep_for(3ms);
    waiter.sleep_for(0ms);
    bool const notified = waiter.block_for(1ms);

    // Verify
    expect(notified);
    expect(timer.delays == delays{ 3'001us });
  };

  "a long wait reads the clock every second"_test = []() {
    // Setup
    fake_clock clock;
    fake_timer timer(clock);
    hal::cortex_m::wfi_waiter waiter(timer, clock);

    // Exercise
    bool const notified = waiter.block_for(2'500ms);

    // Verify
    expect(not notified);
    expect(timer.delays == delays{ 1s, 1s, 500'001us });
  };

  "the longest possible wait can be notified"_test = []() {
    // Setup
    fake_clock clock;
    clock.advance(1h);
    fake_timer timer(clock);
    hal::cortex_m::wfi_waiter waiter(timer, clock);
    timer.on_schedule = [&waiter]() { waiter.notify(); };

    // Exercise
    bool const notified = waiter.block_for(hal::time_duration::max());

    // Verify
    expect(notified);
    expect(timer.delays == delays{ 1s });
  };

  "a wait ends even if the clock stops during sleep"_test = []() {
    // Setup
    fake_clock clock;
    fake_timer timer(clock);
    hal::cortex_m::wfi_waiter waiter(timer, clock);
    timer.clock_stops = true;

    // Exercise
    bool const notified = waiter.block_for(10ms);

    // Verify
    expect(not notified);
    expect(timer.delays == delays{ 10'001us });
  };

  "the previous wait's interrupt doesn't end the next one"_test = []() {
    // Setup
    fake_clock clock;
    fake_timer timer(clock);
    hal::cortex_m::wfi_waiter waiter(timer, clock);
    // Ends the first wait while its timer still runs
    timer.on_schedule = [&waiter]() { waiter.notify(); };
    bool const first = waiter.block_for(10ms);
    std::jthread other;
    timer.on_schedule = [&waiter, &other]() {
      other = std::jthread([&waiter]() {
        std::this_thread::sleep_for(20ms);
        waiter.notify();
      });
    };

    // Exercise
    bool const second = waiter.block_for(10ms);

    // Verify
    expect(first);
    // It would have timed out at once if the first interrupt had counted
    expect(second);
  };
}
