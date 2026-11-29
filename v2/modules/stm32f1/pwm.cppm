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
#include <span>

export module hal.arm_mcu.stm32f1:pwm;

import hal;
import hal.util;
import hal.arm_mcu.stm32_generic;

import :constants;
import :pin;
import :timer;

namespace hal::stm32f1 {
/// Settings for a `pwm`
export struct pwm_settings
{
  /// The frequency every channel runs at
  hal::hertz frequency = 20'000 * mp_units::si::hertz;
};

/**
 * @brief The part of `pwm` that isn't a template
 *
 * Holds the timer and its pins, and implements `hal::pwm16`. Construct a
 * `pwm`, which picks the pins.
 */
export class pwm_base : public hal::pwm16
{
public:
  pwm_base(pwm_base const&) = delete;
  pwm_base& operator=(pwm_base const&) = delete;
  pwm_base(pwm_base&&) = delete;
  pwm_base& operator=(pwm_base&&) = delete;

  /// Stop the counter, turn the outputs off, release the pins, and power the
  /// timer off and release it
  ~pwm_base();

protected:
  /**
   * @brief Claim a timer and its pins, set the remap and start the outputs
   *
   * @param p_remap_value - the value for the timer's AFIO MAPR field
   * @param p_pins - the pins, all on one timer; channel n of `channels()` is
   * pin n. They must outlive the object.
   * @param p_settings - the frequency
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * timer or any of the pins
   */
  pwm_base(u8 p_remap_value,
           std::span<timer_pin const> p_pins,
           pwm_settings const& p_settings);

private:
  /// Takes the pins, checked free, and the index `claim_timer()` returned
  pwm_base(std::span<timer_pin const> p_pins,
           u8 p_index,
           pwm_settings const& p_settings);

  u8 driver_channel_count() override;
  void driver_frequency(hal::hertz p_frequency) override;
  hal::hertz driver_read_frequency() override;
  void driver_duty_cycle(u8 p_channel, upercent16 p_duty_cycle) override;
  void driver_duty_cycles(u8 p_first,
                          std::span<upercent16 const> p_duty_cycles) override;

  hal::stm32_generic::pwm m_driver;
  /// The pins, in `channels()` order, in flash
  std::span<timer_pin const> m_pins;
  /// Each channel's duty cycle, so a frequency change keeps it at full
  /// precision
  std::array<u16, 4> m_duty_cycles{};
  u8 m_index;
};

/**
 * @brief One STM32F1 timer's PWM outputs, which share a frequency
 *
 * The pins are template arguments, named for their timer, such as
 * `timer3::pb4`: TIM3's CH1 on PB4. Each `timer_pin` lists the remaps that put
 * its channel on that pin. At compile time the `pwm` checks that its pins are
 * on one timer, that one remap has all of them, and that none is listed
 * twice, then picks that remap:
 *
 * ```cpp
 * using namespace hal::stm32f1;
 * pwm<timer3::pb4, timer3::pb5, timer3::pb1> motors;  // TIM3's partial remap
 * hal::pwm16_channel const left = motors.channel<timer3::pb4>();
 * h_bridge drive(motors.channels().first(2));       // PB4 and PB5
 * ```
 *
 * Channel n of `channels()` is the nth pin listed, so list outputs that go
 * together next to each other to hand them out as one
 * `hal::pwm16_channel_view`. `channel<Pin>()` names one by its pin; a pin the
 * `pwm` doesn't list doesn't compile. The constructor claims the whole timer
 * and every pin: a timer that runs PWM can't also count delays or a
 * quadrature encoder, since those use the same counter.
 *
 * Each frequency gets the smallest prescaler that fits, so the channels get as
 * many duty cycle steps as the timer clock allows: the timer clock divided by
 * the frequency, up to 65,535. At a 72 MHz timer clock, 20 kHz (the default)
 * has 3,600 steps, about 11.8 bits, and 1.1 kHz or less has the full 65,535.
 * `frequency()` reads the frequency back from the prescaler and reload, rounded
 * to the nearest hertz. 0 Hz gets the lowest, one period every 59.6 s at
 * 72 MHz, and anything above half the timer clock gets half the timer clock.
 *
 * A new frequency or duty cycle takes effect at the start of the next period,
 * and changing the frequency keeps every channel's duty cycle. A
 * `hal::pwm16_channel_view`'s `duty_cycles()` takes effect in the same period
 * for every channel it sets.
 *
 * @tparam Pins - the pins the channels drive, all on one timer
 */
export template<timer_pin... Pins>
class pwm final : public pwm_base
{
public:
  /**
   * @brief Claim the timer and the pins, set the remap and start the outputs
   *
   * Every channel starts at 0%.
   *
   * @param p_settings - the frequency
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * timer or any of the pins
   */
  explicit pwm(pwm_settings const& p_settings = {})
    : pwm_base(remap_value, pins, p_settings)
  {
    static_assert(sizeof...(Pins) > 0,
                  "List the pins the channels will drive, such as "
                  "pwm<timer3::pb4, timer3::pb1>. Each timer's pins are in its "
                  "struct, timer1 to timer5 and timer8, in "
                  "hal.arm_mcu.stm32f1:timer (modules/stm32f1/timer.cppm).");
    // The messages are built at compile time. That is C++26, but GCC 14 and
    // Clang 20, the minimum compilers, also support it in C++23.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wc++26-extensions"
    static_assert(same_timer<sizeof...(Pins)>({ Pins... }),
                  timers_message<sizeof...(Pins)>({ Pins... }));
    static_assert(
      not same_timer<sizeof...(Pins)>({ Pins... }) or
        (common_remaps<sizeof...(Pins)>({ Pins... }) != 0),
      timer_pins_message(
        first_timer(), 4, "All of a pwm's pins must be in one group."));
#pragma GCC diagnostic pop
    static_assert(not has_duplicate_pins<sizeof...(Pins)>({ Pins... }),
                  "A pin is listed more than once");
  }

  /**
   * @brief The channel on one of this `pwm`'s pins
   *
   * @tparam Pin - one of the pins listed in the `pwm`'s type
   * @return hal::pwm16_channel - the channel. It refers to this object and
   * must not outlive it.
   */
  template<timer_pin Pin>
  [[nodiscard]] hal::pwm16_channel channel() [[clang::lifetimebound]]
  {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wc++26-extensions"
    static_assert(position_of<Pin>() < pins.size(),
                  missing_pin_message<sizeof...(Pins)>(Pin, pins));
#pragma GCC diagnostic pop
    // Through the iterator, not operator[], so there is no run-time range
    // check: the static_assert has already checked the position.
    return *(channels().begin() + position_of<Pin>());
  }

private:
  static constexpr std::array<timer_pin, sizeof...(Pins)> pins{ Pins... };
  /// The first pin's timer, for the error messages; an empty list has none
  static consteval peripheral first_timer()
  {
    if constexpr (sizeof...(Pins) == 0) {
      return peripheral::timer1;
    } else {
      return pins[0].timer;
    }
  }

  static constexpr u8 remap_value =
    first_remap(common_remaps<sizeof...(Pins)>(pins));

  /// Where `Pin` is in the list, or the list's size if it isn't there
  template<timer_pin Pin>
  static consteval usize position_of()
  {
    usize index = 0;
    while ((index < pins.size()) and (pins[index].pin != Pin.pin)) {
      index++;
    }
    return index;
  }
};
}  // namespace hal::stm32f1
