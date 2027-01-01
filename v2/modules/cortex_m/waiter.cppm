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

export module hal.arm_mcu.cortex_m:waiter;

import std;

import hal;
import hal.util;

import :system_control;

namespace hal::cortex_m::inline v2 {
/**
 * @brief How long one tick of a clock takes, for turning ticks into a time.
 *
 * Dividing by the frequency takes over 1,000 cycles on a Cortex-M3, which has
 * no 64-bit divide. This divides once, when it's constructed, and then only
 * multiplies.
 */
class tick_period
{
public:
  /**
   * @brief Work out how long a tick takes.
   *
   * @param p_frequency - the clock's frequency
   */
  explicit constexpr tick_period(hertz p_frequency)
  {
    // Long division, 32 bits of the fraction at a time
    constexpr u64 nanoseconds_per_second = time_duration::period::den;
    u64 const frequency = p_frequency.numerical_value_in(hertz::unit);
    u64 const upper = (nanoseconds_per_second % frequency) << 32U;
    u64 const lower = (upper % frequency) << 32U;
    m_whole = static_cast<u32>(nanoseconds_per_second / frequency);
    m_fraction = ((upper / frequency) << 32U) | (lower / frequency);
  }

  /**
   * @brief Get the time that a number of ticks takes.
   *
   * @param p_ticks - the number of ticks
   * @return time_duration - the exact time or up to 2 ns less
   */
  [[nodiscard]] constexpr time_duration time_of(u64 p_ticks) const
  {
    // The high 64 bits of ticks * fraction, from 32-bit multiplies, which a
    // Cortex-M3 does in one instruction each
    constexpr u64 low_mask = 0xFFFF'FFFF;
    u64 const ticks_low = p_ticks & low_mask;
    u64 const ticks_high = p_ticks >> 32U;
    u64 const fraction_low = m_fraction & low_mask;
    u64 const fraction_high = m_fraction >> 32U;
    u64 const high_low =
      (ticks_high * fraction_low) + ((ticks_low * fraction_low) >> 32U);
    u64 const low_high = (ticks_low * fraction_high) + (high_low & low_mask);
    u64 const part =
      (ticks_high * fraction_high) + (high_low >> 32U) + (low_high >> 32U);
    return time_duration(
      static_cast<time_duration::rep>((p_ticks * m_whole) + part));
  }

  /**
   * @brief Get how far `time_of()` has to go up to be sure that a tick passed.
   *
   * @return time_duration - one tick, plus what rounding can hide
   */
  [[nodiscard]] constexpr time_duration one_tick() const
  {
    // 1 ns rounds the tick up, and 2 ns are for what time_of() can be short
    constexpr u32 rounding = 3;
    return time_duration(m_whole + (m_fraction == 0 ? 0 : rounding));
  }

private:
  /// The part of a nanosecond, in units of 2^-64 ns
  u64 m_fraction;
  u32 m_whole;
};

/**
 * @brief Bare-metal waiter that sleeps the CPU with WFI while blocked.
 *
 * This is the waiter provider for single-context ARM Cortex-M applications:
 * everything runs from `main()` and interrupts. A context that blocks puts the
 * CPU to sleep until an interrupt arrives, then re-checks whether it was
 * notified.
 *
 * A `hal::steady_clock` tells the time, and a `hal::timed_interrupt` wakes the
 * CPU when a wait has to end. The timing granularity of every wait is the tick
 * period of the slower of the two.
 *
 * Every deadline is a time on the clock, so any number of them can be in use at
 * once, although there is only one timer.
 *
 * Usage:
 *
 * @code
 * static hal::cortex_m::systick_timer timer(cpu_frequency);
 * static hal::cortex_m::dwt_counter clock(cpu_frequency);
 * static hal::cortex_m::wfi_waiter waiter(timer, clock);  // installs itself
 * hal::sleep_for(10ms);
 * @endcode
 */
export class wfi_waiter final : public hal::waiter
{
public:
  /**
   * @brief Construct a waiter and install it as the waiter of every context.
   *
   * After construction, `hal::current_waiter()` returns this waiter, so
   * construct it before anything waits. Drivers get the current waiter at the
   * start of each operation, and an interrupt can notify it until that
   * operation ends, so this waiter must outlive every operation that waits. In
   * practice that means it needs static storage.
   *
   * @param p_timer - timer used to end timeouts and `sleep_for()` durations.
   * The waiter registers its own callback with it, so it must not already have
   * one, and it must outlive the waiter.
   * @param p_clock - tells the time for deadlines. Its frequency is read here,
   * so set up the CPU's clocks before this. Don't use the same object
   * in an interrupt: a clock such as `hal::cortex_m::dwt_counter` can jump
   * ahead if an interrupt reads it while the waiter does. Give the interrupt a
   * clock object of its own instead.
   * @throws hal::subscription_busy - if p_timer already has a callback
   */
  explicit wfi_waiter(hal::ref<hal::timed_interrupt> p_timer
                      [[clang::lifetimebound]],
                      hal::ref<hal::steady_clock> p_clock
                      [[clang::lifetimebound]])
    : m_timer(p_timer)
    , m_clock(p_clock)
    , m_tick(p_clock->frequency())
    , m_wakeup_subscription(p_timer->on_expire(m_wakeup))
  {
    // Set s_installed first, so the provider never returns a null waiter.
    m_previous_installed = std::exchange(s_installed, this);
    m_previous_provider = hal::set_waiter_provider(&provider);
  }

  wfi_waiter(wfi_waiter const&) = delete;
  wfi_waiter& operator=(wfi_waiter const&) = delete;
  wfi_waiter(wfi_waiter&&) = delete;
  wfi_waiter& operator=(wfi_waiter&&) = delete;

  /**
   * @brief Restore the waiter that was installed before this one.
   *
   * Waiters are expected to be destroyed in the reverse order of their
   * construction, as static and local objects are.
   */
  ~wfi_waiter()
  {
    hal::set_waiter_provider(m_previous_provider);
    s_installed = m_previous_installed;
  }

private:
  /// Sets a flag when the timer expires. The timer interrupt itself is what
  /// wakes the CPU from WFI.
  struct wakeup : public hal::timed_callback
  {
    void callback() noexcept override
    {
      m_expired = true;
    }

    bool volatile m_expired = false;
  };

  static hal::waiter& provider()
  {
    return *s_installed;
  }

  void driver_notify() noexcept override
  {
    m_notified = true;
  }

  void driver_wait() override
  {
    wfi_until([this]() { return m_notified; });
    m_notified = false;
  }

  time_point driver_now() override
  {
    return time_point(m_tick.time_of(m_clock->uptime()));
  }

  bool driver_wait_until(time_point p_deadline) override
  {
    // Check before reading the time. A notification that arrives after the
    // deadline stays latched. Otherwise frequent ones could keep a loop that
    // calls this going forever.
    if (not m_notified and
        not sleep_until_deadline(p_deadline, wake_on::notify)) {
      return false;
    }
    m_notified = false;
    return true;
  }

  void driver_sleep_for(time_duration p_duration) override
  {
    if (p_duration <= time_duration::zero()) {
      return;
    }
    auto const start = now();
    auto const longest = time_point::max() - start;
    std::ignore = sleep_until_deadline(start + std::min(p_duration, longest),
                                       wake_on::deadline);
  }

  void driver_clear() noexcept override
  {
    m_notified = false;
  }

  /// What ends a wait before its deadline
  enum class wake_on : u8
  {
    /// Nothing: only the deadline ends it
    deadline,
    /// A notification
    notify,
  };

  /// Sleep until a deadline, or until notified if `p_wake_on` says so. Returns
  /// false if the deadline passed first.
  bool sleep_until_deadline(time_point p_deadline, wake_on p_wake_on)
  {
    if (p_deadline <= time_point{}) {
      return false;
    }

    // A clock that extends a hardware counter misses time if it isn't read
    // each time the counter rolls over. A 32-bit one does so every 9 seconds at
    // 480 MHz, so read the clock at least this often.
    constexpr time_duration longest_step = std::chrono::seconds(1);

    while (true) {
      auto const left = p_deadline - now();
      bool const last_step = left < longest_step;
      // The deadline may have been made part-way through a tick, so it has only
      // passed once the clock is a tick beyond it.
      auto const delay = last_step ? left + m_tick.one_tick() : longest_step;
      if (delay <= time_duration::zero()) {
        return false;
      }
      start_timer(delay);
      auto const notified = [this, p_wake_on]() {
        return p_wake_on == wake_on::notify and m_notified;
      };
      wfi_until(
        [this, notified]() { return notified() or m_wakeup.m_expired; });

      if (notified()) {
        return true;
      }
      // Once the timer has run for all the time that was left, the wait is
      // over, even for a clock that stops while the CPU sleeps.
      if (last_step) {
        return false;
      }
    }
  }

  void start_timer(time_duration p_delay)
  {
    // A wait that ended with a notification leaves the timer running, so stop
    // it before clearing the flag that it sets.
    m_timer->cancel();
    m_wakeup.m_expired = false;
    m_timer->schedule(p_delay, hal::timer_mode::one_shot);
  }

  inline static wfi_waiter* s_installed = nullptr;

  hal::ref<hal::timed_interrupt> m_timer;
  hal::ref<hal::steady_clock> m_clock;
  tick_period m_tick;
  hal::waiter_provider m_previous_provider = nullptr;
  wfi_waiter* m_previous_installed = nullptr;
  wakeup m_wakeup{};
  bool volatile m_notified = false;
  // Last, so the timer stops calling m_wakeup before it is destroyed.
  hal::subscription m_wakeup_subscription;
};
}  // namespace hal::cortex_m::inline v2
