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
import hal.arm_mcu;

#include <boost/ut.hpp>

namespace {
/// A timer that expires only when a test says so. WFI does nothing on the
/// host, so a wait that isn't over yet would never end. Every test makes sure
/// that a wait is over before it waits.
class fake_timer final : public hal::timed_interrupt
{
public:
  void expire()
  {
    m_scheduled = false;
    m_callback->callback();
  }

  /// Every delay passed to schedule(), in order
  std::vector<hal::time_duration> delays;
  /// Expire inside of schedule(), as a very short delay can
  bool expire_at_once = false;
  /// Expire inside of cancel(), as an interrupt that was already pending can
  bool expire_on_cancel = false;

private:
  bool driver_scheduled() override
  {
    return m_scheduled;
  }

  void driver_schedule(hal::time_duration p_delay, hal::timer_mode) override
  {
    delays.push_back(p_delay);
    m_scheduled = true;
    if (expire_at_once) {
      expire();
    }
  }

  void driver_cancel() noexcept override
  {
    if (expire_on_cancel and m_scheduled) {
      m_callback->callback();
    }
    m_scheduled = false;
  }

  void driver_on_expire(hal::timed_callback& p_callback) override
  {
    m_callback = &p_callback;
  }

  void driver_clear_expire() noexcept override
  {
    m_callback = nullptr;
  }

  hal::timed_callback* m_callback = nullptr;
  bool m_scheduled = false;
};
}  // namespace

int main()
{
  using namespace boost::ut;
  using namespace std::chrono_literals;
  using delays = std::vector<hal::time_duration>;

  "block_for() ends with a notification or when time runs out"_test = []() {
    // Setup
    fake_timer timer;
    hal::cortex_m::wfi_waiter waiter(timer);

    // Exercise
    waiter.notify();
    bool const notified = waiter.block_for(10ms);
    timer.expire_at_once = true;
    bool const timed_out = not waiter.block_for(20ms);

    // Verify
    expect(notified);
    expect(timed_out);
    expect(timer.delays == delays{ 10ms, 20ms });
  };

  "notifications don't start a timeout over"_test = []() {
    // Setup
    fake_timer timer;
    hal::cortex_m::wfi_waiter waiter(timer);
    auto limit = waiter.start_timeout(10ms);

    // Exercise
    waiter.notify();
    bool const first = waiter.block_until(limit);
    waiter.notify();
    bool const second = waiter.block_until(limit);
    timer.expire();
    bool const third = waiter.block_until(limit);

    // Verify
    expect(first);
    expect(second);
    expect(not third);
    expect(timer.delays == delays{ 10ms });
  };

  "a timeout accepts one notification after its time ran out"_test = []() {
    // Setup
    fake_timer timer;
    hal::cortex_m::wfi_waiter waiter(timer);
    auto limit = waiter.start_timeout(10ms);
    timer.expire();

    // Exercise
    waiter.notify();
    bool const first = waiter.block_until(limit);
    waiter.notify();
    bool const second = waiter.block_until(limit);

    // Verify
    expect(first);
    expect(not second);
    expect(timer.delays == delays{ 10ms });
  };

  "a timeout starts over if a sleep used the timer"_test = []() {
    // Setup
    fake_timer timer;
    hal::cortex_m::wfi_waiter waiter(timer);
    auto limit = waiter.start_timeout(10ms);
    timer.expire_at_once = true;

    // Exercise
    waiter.sleep_for(3ms);
    bool const notified = waiter.block_until(limit);

    // Verify
    expect(not notified);
    expect(timer.delays == delays{ 10ms, 3ms, 10ms });
  };

  "a timeout that ran out stays over after the timer is used again"_test =
    []() {
      // Setup
      fake_timer timer;
      hal::cortex_m::wfi_waiter waiter(timer);
      auto limit = waiter.start_timeout(10ms);
      timer.expire();
      waiter.notify();
      bool const accepted = waiter.block_until(limit);

      // Exercise
      // Never expires, so a wait that used it would never end
      auto const other = waiter.start_timeout(1s);
      bool const notified = waiter.block_until(limit);

      // Verify
      expect(accepted);
      expect(not notified);
      expect(other.limit == 1s);
      expect(timer.delays == delays{ 10ms, 1s });
    };

  "the previous timeout's interrupt doesn't end the next one"_test = []() {
    // Setup
    fake_timer timer;
    hal::cortex_m::wfi_waiter waiter(timer);
    waiter.notify();
    bool const first = waiter.block_for(10ms);
    timer.expire_on_cancel = true;

    // Exercise
    auto limit = waiter.start_timeout(20ms);
    waiter.notify();
    bool const second = waiter.block_until(limit);

    // Verify
    expect(first);
    expect(second);
    // It would be true if the first timeout's interrupt had counted
    expect(not limit.late);
  };
}
