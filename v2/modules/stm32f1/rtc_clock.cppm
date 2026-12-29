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

export module hal.arm_mcu.stm32f1:rtc_clock;

import std;

import hal;
import hal.util;

import :clock;
import :constants;
import :power;

namespace hal::stm32f1::inline v2 {
/// @cond INTERNAL
/// Registers of the RTC (RM0008 section 18.4). Each one holds 16 bits or less.
export struct rtc_registers
{
  /// Control register high: turns the RTC's interrupts on
  u32 volatile crh;
  /// Control register low: flags, and the bit that allows changing settings
  u32 volatile crl;
  /// Prescaler load value, high half. Write only.
  u32 volatile prlh;
  /// Prescaler load value, low half. Write only.
  u32 volatile prll;
  /// Prescaler's current value, high half
  u32 volatile divh;
  /// Prescaler's current value, low half
  u32 volatile divl;
  /// Counter, high half
  u32 volatile cnth;
  /// Counter, low half
  u32 volatile cntl;
};

/// Ticks of the RTC's clock in one step of its counter, for `rtc_clock`
export constexpr u32 rtc_ticks_per_count = 32'768;

/**
 * @brief Combine the RTC's counter and prescaler into one count of ticks
 *
 * @param p_registers - the RTC's registers, with a prescaler load value of
 * `rtc_ticks_per_count - 1`
 * @return u64 - ticks of the RTC's clock since the counter was 0
 */
export [[nodiscard]] u64 read_rtc_ticks(rtc_registers const& p_registers);
/// @endcond

/**
 * @brief The STM32F1's real-time clock (RTC) as a 64-bit `hal::steady_clock`
 *
 * It counts every tick of the clock that `configure_clocks()` gives the RTC.
 * With the usual 32.768 kHz crystal, a tick is 30.5 us.
 *
 * - **Uses no timer and no interrupt.** The hardware counts up to 2^47 ticks by
 *   itself, 136 years with the usual crystal. `uptime()` stays right however
 *   rarely it's called.
 * - **Keeps its rate when the CPU's clock changes**, unlike the clocks that use
 *   a timer or `hal::cortex_m::dwt_counter`.
 *
 * How accurate it is depends on the RTC's source:
 *
 * | `rtc_source`                         | `frequency()`                 |
 * | ------------------------------------ | ----------------------------- |
 * | `low_speed_external`                 | the crystal's, best for time  |
 * | `high_speed_external_divided_by_128` | the main oscillator's / 128   |
 * | `low_speed_internal`                 | 40 kHz, really 30 to 60 kHz   |
 *
 * ```cpp
 * hal::stm32f1::configure_clocks({
 *   .low_speed_external = 32'768 * Hz,
 *   .rtc = {
 *     .enable = true,
 *     .source = hal::stm32f1::rtc_source::low_speed_external,
 *   },
 * });
 * static hal::stm32f1::rtc_clock clock;
 * ```
 */
export class rtc_clock final : public hal::steady_clock
{
public:
  /**
   * @brief Claim the RTC and start counting from 0
   *
   * The time that the RTC kept from before a reset is lost.
   *
   * Waits for the RTC's source to start, which takes seconds for a crystal: ST
   * lists a typical 2.5 s at 25 C, 6 s at 0 C and 60 s at -40 C. It sleeps with
   * `hal::sleep_for()`, so other contexts can run.
   *
   * @param p_time_limit - the longest to wait for the source to start
   * @throws hal::operation_not_supported - if `configure_clocks()` didn't turn
   * the RTC on, or its source's frequency is 0 Hz
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * RTC
   * @throws hal::timed_out - if the source didn't start in time, such as when
   * the board has no crystal
   */
  explicit rtc_clock(
    hal::time_duration p_time_limit = std::chrono::seconds(10));

  rtc_clock(rtc_clock const&) = delete;
  rtc_clock& operator=(rtc_clock const&) = delete;
  rtc_clock(rtc_clock&&) = delete;
  rtc_clock& operator=(rtc_clock&&) = delete;

  /// Release the RTC, which keeps counting
  ~rtc_clock();

private:
  /// The peripheral, already claimed
  struct claimed_rtc
  {};

  explicit rtc_clock(claimed_rtc);

  /// Claims the RTC if its clock is on
  static claimed_rtc claim_rtc();

  /// Sleeps until a bit of the control register is 1
  void wait_for(hal::bit_mask p_flag, hal::time_duration p_time_limit);

  hal::hertz driver_frequency() override;
  u64 driver_uptime() override;
};
}  // namespace hal::stm32f1::inline v2
