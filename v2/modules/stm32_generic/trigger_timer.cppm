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

export module hal.arm_mcu.stm32_generic:trigger_timer;

import std;

import hal;
import hal.util;

import :pwm;
import :registers;

namespace hal::stm32_generic::inline v2 {
/**
 * @brief A timer that starts another peripheral's work at a steady rate
 *
 * The counter counts up from 0 to ARR, and each time it wraps it sends a pulse
 * out on the timer's trigger output (TRGO). An ADC or DAC that listens to it
 * converts one sample per pulse, with no help from the CPU.
 *
 * This class is meant to only be used by platform libraries or drivers.
 */
export class trigger_timer
{
public:
  /**
   * @brief Construct over a timer's registers
   *
   * Doesn't touch the hardware.
   *
   * @param p_address - the timer's base address
   */
  explicit trigger_timer(void* p_address)
    : m_reg(timer_reg::from(p_address))
  {
  }

  /**
   * @brief Set the time between pulses. The next `reset()` loads it.
   *
   * @param p_period - the counter settings, from `pwm_periods()`
   * @pre The timer is powered on and stopped.
   */
  void period(counter_period p_period) noexcept
  {
    m_reg->prescale_register = p_period.prescaler - 1U;
    m_reg->auto_reload_register = p_period.reload - 1U;
  }

  /**
   * @brief The time between pulses
   *
   * @return u32 - timer clock cycles from one pulse to the next
   * @pre The timer is powered on.
   */
  [[nodiscard]] u32 period_cycles() const noexcept
  {
    return (m_reg->prescale_register + 1U) * (m_reg->auto_reload_register + 1U);
  }

  /**
   * @brief Load the period and set the counter to 0
   *
   * Sends a pulse, so call it before the peripheral listens for them.
   *
   * @pre The timer is powered on and stopped.
   */
  void reset() noexcept
  {
    bit_modify(m_reg->control_register_2)
      .insert<timer_bits::control_2::master_mode>(
        timer_bits::control_2::master_mode_update);
    m_reg->event_generator_register =
      timer_bits::update_generation.value<u32>();
  }

  /**
   * @brief Start counting. The first pulse comes one period later.
   *
   * Does nothing if the timer is already counting.
   *
   * @pre The timer is powered on.
   */
  void start() noexcept
  {
    bit_modify(m_reg->control_register)
      .set<timer_bits::control::counter_enable>();
  }

  /**
   * @brief Stop counting, once the work the last pulse started is over
   *
   * Waits until `p_counts` have passed since the last pulse, or until the next
   * pulse. Call it after the peripheral stops listening for pulses, so nothing
   * new starts during the wait. Returns right away if the timer isn't
   * counting.
   *
   * @param p_counts - how far the counter gets while the peripheral works
   * @pre The timer is powered on.
   */
  void stop_after(u32 p_counts) noexcept
  {
    // Every status flag clears when a 0 is written to it
    m_reg->status_register = 0;
    while (hal::bit_is_set<timer_bits::control::counter_enable>(
             m_reg->control_register) and
           (m_reg->counter_register < p_counts) and
           not hal::bit_is_set<timer_bits::update_interrupt_flag>(
             m_reg->status_register)) {
      continue;
    }
    bit_modify(m_reg->control_register)
      .clear<timer_bits::control::counter_enable>();
  }

private:
  timer_reg* m_reg;
};
}  // namespace hal::stm32_generic::inline v2
