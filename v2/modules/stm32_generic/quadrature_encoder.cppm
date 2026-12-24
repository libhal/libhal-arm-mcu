// Copyright 2024 - 2026 Khalil Estell and the libhal contributors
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

export module hal.arm_mcu.stm32_generic:quadrature_encoder;

import std;

import hal;
import hal.util;
import hal.arm_mcu.cortex_m;

import :registers;

namespace hal::stm32_generic::inline v2 {
/**
 * @brief A quadrature encoder count shared by the STM32 timers
 *
 * Runs the timer in encoder mode 3: the counter counts every edge of both
 * TI1 and TI2, four counts per encoder pulse, up or down by which input leads.
 *
 * The 16-bit counter is never written while it counts, so no edge is ever
 * lost. Instead, the counter keeps a checkpoint: the counter's value when the
 * position was last brought up to date. CH3 and CH4 compare against points
 * 16,384 counts above and below it, and when the counter reaches either, the
 * platform driver calls `update()` from the timer's capture/compare
 * interrupt. That adds the counts since the checkpoint to the 64-bit position
 * and moves the checkpoint, and both compare points, to where the counter is.
 *
 * So after any interrupt, the next one is 16,384 counts of travel away in
 * either direction. A shaft that jitters, even right at a compare point,
 * interrupts once at most. At steady speed it interrupts once every 16,384
 * counts: 61 times a second at 1 million counts a second.
 *
 * The counts since the checkpoint are the counter's difference from it, read
 * as a signed 16-bit number. That is exact as long as the counter moves less
 * than 32,768 counts from the checkpoint before the next `update()`, which
 * leaves 16,384 counts of travel for interrupt latency.
 *
 * TIM1 and TIM8 have a capture/compare interrupt separate from their update
 * interrupt; the others have one interrupt for everything.
 *
 * This class is meant to only be used by platform libraries or drivers.
 */
export class quadrature_counter
{
public:
  /**
   * @brief Construct over a timer's registers
   *
   * Doesn't touch the hardware.
   *
   * @param p_address - the timer's base address
   */
  explicit quadrature_counter(void* p_address)
    : m_reg(timer_reg::from(p_address))
  {
  }

  /**
   * @brief Start counting from 0 in encoder mode 3
   *
   * Both inputs are filtered: an edge must hold for 8 timer clock cycles to
   * count, 111 ns at 72 MHz.
   *
   * @pre The timer is powered on.
   */
  void start() noexcept
  {
    stop();
    m_position = 0;
    m_checkpoint = 0;

    bit_modify(m_reg->control_register)
      .clear<control::center_aligned_mode>()
      .clear<control::one_pulse_mode>();
    // CC1S = CC2S = 0b01: IC1 on TI1 and IC2 on TI2, each with the filter
    m_reg->capture_compare_mode_register = bit_value<u32>(0)
                                             .insert<mode::cc1_select>(0b01U)
                                             .insert<mode::ic1_filter>(filter)
                                             .insert<mode::cc2_select>(0b01U)
                                             .insert<mode::ic2_filter>(filter)
                                             .get();
    // CH3 and CH4: output compare, frozen (OCxM = 0b000), no preload, so a
    // new compare value applies at once. Their outputs stay off.
    m_reg->capture_compare_mode_register_2 = 0;
    // CC1P = CC2P = 0: count the inputs as they are, not inverted
    m_reg->cc_enable_register = 0;
    bit_modify(m_reg->peripheral_control_register)
      .insert<slave_mode_select>(encoder_mode_3);
    m_reg->prescale_register = 0;
    m_reg->auto_reload_register = 0xFFFF;
    // Load the prescaler, then start from 0
    m_reg->event_generator_register = update_generation.value<u32>();
    m_reg->counter_register = 0;
    set_compares(0);
    clear_compare_flags();
    bit_modify(m_reg->interrupt_enable_register)
      .set<compare_3_interrupt_enable>()
      .set<compare_4_interrupt_enable>();
    bit_modify(m_reg->control_register).set<control::counter_enable>();
  }

  /**
   * @brief Stop counting. `count()` keeps returning the last count.
   *
   * @pre The timer is powered on.
   */
  void stop() noexcept
  {
    bit_modify(m_reg->control_register).clear<control::counter_enable>();
    bit_modify(m_reg->interrupt_enable_register)
      .clear<compare_3_interrupt_enable>()
      .clear<compare_4_interrupt_enable>();
  }

  /**
   * @brief Handle the capture/compare interrupt: move the checkpoint
   *
   * Call from the timer's capture/compare interrupt. Calling it at any other
   * time is harmless: it only brings the position up to date.
   *
   * @pre The timer is powered on.
   */
  void update() noexcept
  {
    // Masked so a higher-priority interrupt calling count() can't see the
    // position and checkpoint from different moments.
    cortex_m::interrupt_mask_guard const mask;
    auto const counter = read_counter();
    m_position = m_position + counts_since(m_checkpoint, counter);
    m_checkpoint = counter;
    set_compares(counter);
    // After the new compare values, so a flag the old ones raised since the
    // read doesn't call this again. The new ones are 16,384 counts away.
    clear_compare_flags();
  }

  /**
   * @brief Counts since `start()`: four per encoder pulse, signed
   *
   * Safe to call from any context, including with interrupts masked, as long
   * as the counter moves less than 32,768 counts from the checkpoint before
   * `update()` runs. With interrupts masked, that is at least 16,384 counts
   * of travel.
   *
   * @return i64 - counts since the counter started
   * @pre The timer is powered on.
   */
  [[nodiscard]] i64 count() noexcept
  {
    cortex_m::interrupt_mask_guard const mask;
    return m_position + counts_since(m_checkpoint, read_counter());
  }

private:
  /// Bit masks for TIMx_CR1
  struct control
  {
    static constexpr auto counter_enable = hal::bit_mask::from<0>();
    static constexpr auto one_pulse_mode = hal::bit_mask::from<3>();
    static constexpr auto center_aligned_mode = hal::bit_mask::from<5, 6>();
  };
  /// Bit masks for TIMx_CCMR1 in input capture mode
  struct mode
  {
    static constexpr auto cc1_select = hal::bit_mask::from<0, 1>();
    static constexpr auto ic1_filter = hal::bit_mask::from<4, 7>();
    static constexpr auto cc2_select = hal::bit_mask::from<8, 9>();
    static constexpr auto ic2_filter = hal::bit_mask::from<12, 15>();
  };
  /// SMS in TIMx_SMCR
  static constexpr auto slave_mode_select = hal::bit_mask::from<0, 2>();
  /// SMS = 0b011: count both edges of both inputs
  static constexpr u32 encoder_mode_3 = 0b011;
  /// ICxF = 0b0011: sample at the timer clock, 8 samples must agree
  static constexpr u32 filter = 0b0011;
  /// CC3IE and CC4IE in TIMx_DIER
  static constexpr auto compare_3_interrupt_enable = hal::bit_mask::from<3>();
  static constexpr auto compare_4_interrupt_enable = hal::bit_mask::from<4>();
  /// CC3IF and CC4IF in TIMx_SR
  static constexpr auto compare_flags = hal::bit_mask::from<3, 4>();
  /// UG in TIMx_EGR
  static constexpr auto update_generation = hal::bit_mask::from<0>();
  /// How far the compare points are from the checkpoint, in counts
  static constexpr u32 compare_distance = 16'384;

  /**
   * @brief The counts from the checkpoint to the counter, signed
   *
   * The difference, modulo 65,536, read as a signed 16-bit number.
   */
  static i64 counts_since(u32 p_checkpoint, u32 p_counter) noexcept
  {
    auto const difference = (p_counter - p_checkpoint) & 0xFFFFU;
    return (difference < 0x8000U) ? static_cast<i64>(difference)
                                  : (static_cast<i64>(difference) - 65'536);
  }

  u32 read_counter() noexcept
  {
    return m_reg->counter_register & 0xFFFFU;
  }

  /// Compare 16,384 counts above and below `p_checkpoint`
  void set_compares(u32 p_checkpoint) noexcept
  {
    m_reg->capture_compare_register_3 =
      (p_checkpoint + compare_distance) & 0xFFFFU;
    m_reg->capture_compare_register_4 =
      (p_checkpoint - compare_distance) & 0xFFFFU;
  }

  void clear_compare_flags() noexcept
  {
    // The status flags are cleared by writing 0. Writing 1 leaves them as
    // they are, so only CC3IF and CC4IF clear.
    m_reg->status_register = ~compare_flags.value<u32>();
  }

  timer_reg* m_reg;
  i64 volatile m_position = 0;
  u32 volatile m_checkpoint = 0;
};
}  // namespace hal::stm32_generic::inline v2
