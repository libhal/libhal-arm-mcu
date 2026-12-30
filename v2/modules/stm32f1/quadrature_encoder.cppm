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

export module hal.arm_mcu.stm32f1:quadrature_encoder;

import std;

import hal;
import hal.util;
import hal.arm_mcu.stm32_generic;

import :constants;
import :pin;
import :timer;

namespace hal::stm32f1::inline v2 {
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

protected:
  /**
   * @brief Claim a timer and its CH1 and CH2 pins, and start counting from 0
   *
   * @param p_remap_value - the value for the timer's AFIO MAPR field
   * @param p_pins - the CH1 and CH2 pins, on one timer
   * @param p_pulses_per_revolution - see `quadrature_encoder`
   * @throws hal::argument_out_of_domain - if `p_pulses_per_revolution` is 0
   * or more than 1,073,741,823
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * timer or either pin
   */
  quadrature_encoder_base(u8 p_remap_value,
                          std::array<timer_pin, 2> p_pins,
                          u32 p_pulses_per_revolution);

private:
  static void handle_update(void* p_self) noexcept;

  i64 driver_read() override;
  hal::rotation_scale driver_scale() override;

  u32 m_counts_per_revolution;
  std::array<pin, 2> m_pins;
  u8 m_index;
  hal::stm32_generic::quadrature_counter m_counter;
};

/**
 * @brief One STM32F1 timer as a quadrature encoder `hal::rotation_sensor`
 *
 * A relative, infinite rotation sensor: it reads 0 at construction and counts
 * in both directions with no limit. The encoder's A and B pins are template
 * arguments, named for their timer: A goes on the timer's CH1 pin and B on
 * CH2, and the timer's AFIO remap is picked from them at compile time. Pins
 * that aren't CH1 and CH2 of one remap of one timer don't compile, and the
 * error lists the pins that are. A leading B counts up; swap the wires, or
 * negate the reading, to count the other way.
 *
 * ```cpp
 * using namespace hal::stm32f1;
 * quadrature_encoder<timer3::pa6, timer3::pa7> wheel(1'000);  // 1,000 lines
 * auto const counts = wheel.read();                         // i64, exact
 * auto const angle = hal::to_microdegrees(counts, wheel.scale());
 * ```
 *
 * Each of the 11 pairs also has an alias, such as `timer3_pa6_pa7_encoder`.
 *
 * `read()` is the count, four per pulse of one output, and `scale()` is
 * `4 * pulses_per_revolution` counts per turn of the encoder's shaft. Gear
 * ratios after it are the application's.
 *
 * The timer counts every edge of both inputs. Its CH3 and CH4 compares
 * interrupt whenever the 16-bit counter moves 16,384 counts from where the
 * last interrupt left it, and each interrupt adds that movement to a 64-bit
 * count. So `read()` never needs to be called on a schedule, and a shaft that
 * jitters in place interrupts once at most. At steady speed the interrupt
 * comes once every 16,384 counts: 61 times a second at 1 million counts a
 * second. Each interrupt must run before the shaft moves another 16,384
 * counts, which also bounds how long interrupts can stay masked. Both inputs
 * have a 40 kOhm pull-up, for open collector encoders, and a filter: an edge
 * must hold for 8 timer clock cycles, 111 ns at 72 MHz, to count. See
 * `hal::stm32_generic::quadrature_counter`.
 *
 * Claims the whole timer: a timer that counts an encoder can't also run PWM
 * or count delays, since those use the same counter.
 *
 * @tparam A - the encoder's A output, on its timer's CH1 pin
 * @tparam B - the encoder's B output, on the same timer's CH2 pin
 */
export template<timer_pin A, timer_pin B>
class quadrature_encoder final : public quadrature_encoder_base
{
public:
// The messages are built at compile time. That is C++26, but GCC 14 and
// Clang 20, the minimum compilers, also support it in C++23.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wc++26-extensions"
  static_assert(same_timer<2>({ A, B }), timers_message<2>({ A, B }));
  static_assert(not same_timer<2>({ A, B }) or
                  ((A.channel == timer_channel::ch1) and
                   (B.channel == timer_channel::ch2) and
                   (common_remaps<2>({ A, B }) != 0)),
                timer_pins_message(A.timer, 2, "A goes on CH1 and B on CH2."));
#pragma GCC diagnostic pop

  /**
   * @brief Claim the timer and the pins, and start counting from 0
   *
   * @param p_pulses_per_revolution - pulses of one encoder output per turn of
   * its shaft: the encoder's PPR or line count
   * @throws hal::argument_out_of_domain - if `p_pulses_per_revolution` is 0
   * or more than 1,073,741,823, whose four counts per pulse don't fit a `u32`
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * timer or either pin
   */
  explicit quadrature_encoder(u32 p_pulses_per_revolution)
    : quadrature_encoder_base(remap_value, { A, B }, p_pulses_per_revolution)
  {
  }

private:
  static constexpr u8 remap_value = first_remap(common_remaps<2>({ A, B }));
};

/**
 * @name Encoder pairs
 *
 * Every CH1 and CH2 pair, one per remap that moves them, as aliases of
 * `quadrature_encoder`.
 */
///@{
/// TIM1 on PA8 and PA9
export using timer1_pa8_pa9_encoder =
  quadrature_encoder<timer1::pa8, timer1::pa9>;
/// TIM1 on PE9 and PE11 (100- and 144-pin packages)
export using timer1_pe9_pe11_encoder =
  quadrature_encoder<timer1::pe9, timer1::pe11>;
/// TIM2 on PA0 and PA1
export using timer2_pa0_pa1_encoder =
  quadrature_encoder<timer2::pa0, timer2::pa1>;
/// TIM2 on PA15 and PB3 (JTAG pins)
export using timer2_pa15_pb3_encoder =
  quadrature_encoder<timer2::pa15, timer2::pb3>;
/// TIM3 on PA6 and PA7
export using timer3_pa6_pa7_encoder =
  quadrature_encoder<timer3::pa6, timer3::pa7>;
/// TIM3 on PB4 and PB5 (PB4 is a JTAG pin)
export using timer3_pb4_pb5_encoder =
  quadrature_encoder<timer3::pb4, timer3::pb5>;
/// TIM3 on PC6 and PC7 (64-pin and larger packages)
export using timer3_pc6_pc7_encoder =
  quadrature_encoder<timer3::pc6, timer3::pc7>;
/// TIM4 on PB6 and PB7
export using timer4_pb6_pb7_encoder =
  quadrature_encoder<timer4::pb6, timer4::pb7>;
/// TIM4 on PD12 and PD13 (100- and 144-pin packages)
export using timer4_pd12_pd13_encoder =
  quadrature_encoder<timer4::pd12, timer4::pd13>;
/// TIM5 on PA0 and PA1 (high-density and larger parts)
export using timer5_pa0_pa1_encoder =
  quadrature_encoder<timer5::pa0, timer5::pa1>;
/// TIM8 on PC6 and PC7 (high-density and larger parts)
export using timer8_pc6_pc7_encoder =
  quadrature_encoder<timer8::pc6, timer8::pc7>;
///@}
}  // namespace hal::stm32f1::inline v2
