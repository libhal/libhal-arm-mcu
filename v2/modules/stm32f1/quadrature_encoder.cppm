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

module;

#include <array>

export module hal.arm_mcu.stm32f1:quadrature_encoder;

import hal;
import hal.util;
import hal.arm_mcu.stm32_generic;

import :constants;
import :pin;
import :timer;

namespace hal::stm32f1 {
/**
 * @brief The part of `quadrature_encoder` that isn't a template
 *
 * Holds the timer and implements `hal::rotation_sensor`. Construct a
 * `quadrature_encoder`, which picks the pins.
 */
export class quadrature_encoder_base : public hal::rotation_sensor
{
public:
  quadrature_encoder_base(quadrature_encoder_base const&) = delete;
  quadrature_encoder_base& operator=(quadrature_encoder_base const&) = delete;
  quadrature_encoder_base(quadrature_encoder_base&&) = delete;
  quadrature_encoder_base& operator=(quadrature_encoder_base&&) = delete;

  /// Stop counting, release the pins, power the timer off and release it
  ~quadrature_encoder_base();

  /**
   * @brief Counts since construction: four per pulse, signed
   *
   * The exact count that `read()` converts to revolutions. A `float` holds
   * whole counts only up to 16,777,216, so for long distances, such as
   * odometry, use this instead.
   *
   * @return i64 - counts since construction, negative if it turned backward
   */
  [[nodiscard]] i64 count();

protected:
  /**
   * @brief Claim a timer and its CH1 and CH2 pins, and start counting from 0
   *
   * @param p_id - the timer
   * @param p_remap_value - the value for the timer's AFIO MAPR field
   * @param p_pins - the CH1 and CH2 pins
   * @param p_pulses_per_revolution - see `quadrature_encoder`
   * @throws hal::argument_out_of_domain - if `p_pulses_per_revolution` isn't
   * a positive, finite number
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * timer or either pin
   */
  quadrature_encoder_base(peripheral p_id,
                          u8 p_remap_value,
                          std::array<pin, 2> p_pins,
                          float p_pulses_per_revolution);

private:
  static void handle_update(void* p_self) noexcept;

  hal::revolutions driver_read() override;

  float m_counts_per_revolution;
  std::array<pin, 2> m_pins;
  u8 m_index;
  hal::stm32_generic::quadrature_counter m_counter;
};

/**
 * @brief One STM32F1 timer as a quadrature encoder `hal::rotation_sensor`
 *
 * A relative, infinite rotation sensor: it reads 0 at construction and counts
 * turns in both directions with no limit. The timer and the encoder's A and
 * B pins are template arguments: A goes on the timer's CH1 pin and B on CH2,
 * and the timer's AFIO remap is picked from them at compile time. Pins that
 * aren't CH1 and CH2 of one remap don't compile, and the error lists the
 * pins that are. A leading B counts up; swap the pins, or negate the
 * reading, to count the other way.
 *
 * ```cpp
 * hal::stm32f1::quadrature_encoder<hal::stm32f1::peripheral::timer3,
 *                                  hal::stm32f1::pa6,
 *                                  hal::stm32f1::pa7>
 *   encoder(100.0f);  // 100 pulses per turn
 * ```
 *
 * CH1 and CH2 of each timer, by remap (RM0008 Tables 43 to 46):
 *
 * - TIM1: PA8, PA9. Full remap: PE9, PE11.
 * - TIM2: PA0, PA1. Partial and full remaps: PA15, PB3.
 * - TIM3: PA6, PA7. Partial remap: PB4, PB5. Full remap: PC6, PC7.
 * - TIM4: PB6, PB7. Full remap: PD12, PD13.
 * - TIM5: PA0, PA1.
 * - TIM8: PC6, PC7.
 *
 * The full remaps of TIM1 and TIM4 exist only on 100- and 144-pin packages,
 * and TIM3's on 64-pin and larger. TIM5 and TIM8 exist only on high-density
 * and larger parts, such as the STM32F103ZG; on other parts, constructing
 * them is undefined behavior. PA15, PB3 and PB4 are JTAG pins: they read
 * nothing until the debug port is switched to SWD only or off.
 *
 * The timer counts every edge of both inputs, four counts per pulse of one
 * output. Its CH3 and CH4 compares interrupt whenever the 16-bit counter
 * moves 16,384 counts from where the last interrupt left it, and each
 * interrupt adds that movement to a 64-bit count. So `read()` never needs
 * to be called on a schedule, and a shaft that jitters in place interrupts
 * once at most. At steady speed the interrupt comes once every 16,384
 * counts: 61 times a second at 1 million counts a second. Each interrupt
 * must run before the shaft moves another 16,384 counts, which also bounds
 * how long interrupts can stay masked. Both inputs have a 40 kOhm pull-up,
 * for open collector encoders, and a filter: an edge must hold for 8 timer
 * clock cycles, 111 ns at 72 MHz, to count. See
 * `hal::stm32_generic::quadrature_counter`.
 *
 * Claims the whole timer: a timer that counts an encoder can't also run PWM
 * or count delays, since those use the same counter.
 *
 * @tparam Timer - the timer: TIM1 to TIM5 or TIM8
 * @tparam A - the encoder's A output, on the timer's CH1 pin
 * @tparam B - the encoder's B output, on the timer's CH2 pin
 */
export template<peripheral Timer, pin A, pin B>
class quadrature_encoder final : public quadrature_encoder_base
{
public:
// The message is built at compile time. That is C++26, but GCC 14 and
// Clang 20, the minimum compilers, also support it in C++23.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wc++26-extensions"
  static_assert(find_encoder_pin_set(Timer, A, B) < timer_pin_sets.size(),
                timer_pins_message(Timer, 2, "A goes on CH1 and B on CH2."));
#pragma GCC diagnostic pop

  /**
   * @brief Claim the timer and the pins, and start counting from 0
   *
   * @param p_pulses_per_revolution - pulses of one encoder output per turn
   * of what `read()` measures: the encoder's PPR or line count, times any
   * gear ratio after it. Need not be a whole number.
   * @throws hal::argument_out_of_domain - if `p_pulses_per_revolution` isn't
   * a positive, finite number
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * timer or either pin
   */
  explicit quadrature_encoder(float p_pulses_per_revolution)
    : quadrature_encoder_base(Timer,
                              remap_value,
                              { A, B },
                              p_pulses_per_revolution)
  {
  }

private:
  /// The timer's remap with A on CH1 and B on CH2, found at compile time
  static constexpr u8 remap_value =
    timer_pin_sets[find_encoder_pin_set(Timer, A, B)].remap_value;
};
}  // namespace hal::stm32f1
