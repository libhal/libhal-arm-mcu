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
#include <bit>
#include <cstdint>
#include <string>

export module hal.arm_mcu.stm32f1:timer;

import hal;
import hal.util;
import hal.arm_mcu.stm32_generic;

import :constants;
import :pin;

namespace hal::stm32f1 {
/**
 * @brief Two timers that can chain into a `chained_32bit_timer_clock`
 *
 * One timer counts the timer clock and the other counts its wraps through an
 * internal trigger input, which only some pairs are wired for (RM0008 Tables
 * 82 and 86). The clock picks which timer does which, so every pair here
 * works. TIM6 and TIM7 can't chain, and neither can TIM3 with TIM8.
 *
 * The `_high_density` pairs use TIM5 or TIM8, which exist only on
 * high-density and larger parts, such as the STM32F103ZG. On other parts,
 * constructing a clock from one of them is undefined behavior.
 */
export enum class timer_pair : u8 {
  timer1_timer2,
  timer1_timer3,
  timer1_timer4,
  timer2_timer3,
  timer2_timer4,
  timer3_timer4,
  timer1_timer5_high_density,
  timer1_timer8_high_density,
  timer2_timer5_high_density,
  timer2_timer8_high_density,
  timer3_timer5_high_density,
  timer4_timer5_high_density,
  timer4_timer8_high_density,
  timer5_timer8_high_density,
};

/// One of a timer's four channels
using timer_channel = hal::stm32_generic::timer_channel;

/**
 * @brief One of a timer's channel pins: the timer, the channel, the pin, and
 * the AFIO remaps that put the channel on that pin
 *
 * Use the constants in the structs that follow, one per timer with channel
 * pins (`timer1` to `timer5` and `timer8`), named for the pin: `timer3::pb4` is
 * TIM3's CH1 on PB4. Drivers such as `pwm` and `quadrature_encoder` take them
 * as template arguments, and check at compile time that their pins fit together
 * on one timer and one remap (RM0008 Tables 43 to 46).
 *
 * TIM1's partial remap moves only ETR, BKIN and the complementary outputs, so
 * its CH1 to CH4 pins are the same as with no remap. TIM5 and TIM8 exist only
 * on high-density and larger parts, such as the STM32F103ZG; on other parts,
 * using them is undefined behavior. PA15, PB3 and PB4 are JTAG pins: they do
 * nothing for a timer until the debug port is switched to SWD only or off.
 */
export struct timer_pin
{
  /// The timer
  peripheral timer;
  /// The timer's channel on this pin
  hal::stm32_generic::timer_channel channel;
  /// The pin
  stm32f1::pin pin;
  /// Bit n set: remap field value n puts the channel on this pin
  u8 remaps;
};

/// TIM1's channel pins (RM0008 Tables 43 to 46)
export struct timer1
{
  /// CH1 on PA8 (TIM1_REMAP = 0b00 or 0b01)
  static constexpr timer_pin pa8{ .timer = peripheral::timer1,
                                  .channel = timer_channel::ch1,
                                  .pin = stm32f1::pa8,
                                  .remaps = 0b0011 };
  /// CH2 on PA9 (TIM1_REMAP = 0b00 or 0b01)
  static constexpr timer_pin pa9{ .timer = peripheral::timer1,
                                  .channel = timer_channel::ch2,
                                  .pin = stm32f1::pa9,
                                  .remaps = 0b0011 };
  /// CH3 on PA10 (TIM1_REMAP = 0b00 or 0b01)
  static constexpr timer_pin pa10{ .timer = peripheral::timer1,
                                   .channel = timer_channel::ch3,
                                   .pin = stm32f1::pa10,
                                   .remaps = 0b0011 };
  /// CH4 on PA11 (TIM1_REMAP = 0b00 or 0b01)
  static constexpr timer_pin pa11{ .timer = peripheral::timer1,
                                   .channel = timer_channel::ch4,
                                   .pin = stm32f1::pa11,
                                   .remaps = 0b0011 };
  /// CH1 on PE9 (TIM1_REMAP = 0b11; 100- and 144-pin packages)
  static constexpr timer_pin pe9{ .timer = peripheral::timer1,
                                  .channel = timer_channel::ch1,
                                  .pin = stm32f1::pe9,
                                  .remaps = 0b1000 };
  /// CH2 on PE11 (TIM1_REMAP = 0b11; 100- and 144-pin packages)
  static constexpr timer_pin pe11{ .timer = peripheral::timer1,
                                   .channel = timer_channel::ch2,
                                   .pin = stm32f1::pe11,
                                   .remaps = 0b1000 };
  /// CH3 on PE13 (TIM1_REMAP = 0b11; 100- and 144-pin packages)
  static constexpr timer_pin pe13{ .timer = peripheral::timer1,
                                   .channel = timer_channel::ch3,
                                   .pin = stm32f1::pe13,
                                   .remaps = 0b1000 };
  /// CH4 on PE14 (TIM1_REMAP = 0b11; 100- and 144-pin packages)
  static constexpr timer_pin pe14{ .timer = peripheral::timer1,
                                   .channel = timer_channel::ch4,
                                   .pin = stm32f1::pe14,
                                   .remaps = 0b1000 };
};

/// TIM2's channel pins (RM0008 Tables 43 to 46)
export struct timer2
{
  /// CH1 on PA0 (TIM2_REMAP = 0b00 or 0b10)
  static constexpr timer_pin pa0{ .timer = peripheral::timer2,
                                  .channel = timer_channel::ch1,
                                  .pin = stm32f1::pa0,
                                  .remaps = 0b0101 };
  /// CH2 on PA1 (TIM2_REMAP = 0b00 or 0b10)
  static constexpr timer_pin pa1{ .timer = peripheral::timer2,
                                  .channel = timer_channel::ch2,
                                  .pin = stm32f1::pa1,
                                  .remaps = 0b0101 };
  /// CH3 on PA2 (TIM2_REMAP = 0b00 or 0b01)
  static constexpr timer_pin pa2{ .timer = peripheral::timer2,
                                  .channel = timer_channel::ch3,
                                  .pin = stm32f1::pa2,
                                  .remaps = 0b0011 };
  /// CH4 on PA3 (TIM2_REMAP = 0b00 or 0b01)
  static constexpr timer_pin pa3{ .timer = peripheral::timer2,
                                  .channel = timer_channel::ch4,
                                  .pin = stm32f1::pa3,
                                  .remaps = 0b0011 };
  /// CH1 on PA15 (TIM2_REMAP = 0b01 or 0b11; a JTAG pin)
  static constexpr timer_pin pa15{ .timer = peripheral::timer2,
                                   .channel = timer_channel::ch1,
                                   .pin = stm32f1::pa15,
                                   .remaps = 0b1010 };
  /// CH2 on PB3 (TIM2_REMAP = 0b01 or 0b11; a JTAG pin)
  static constexpr timer_pin pb3{ .timer = peripheral::timer2,
                                  .channel = timer_channel::ch2,
                                  .pin = stm32f1::pb3,
                                  .remaps = 0b1010 };
  /// CH3 on PB10 (TIM2_REMAP = 0b10 or 0b11)
  static constexpr timer_pin pb10{ .timer = peripheral::timer2,
                                   .channel = timer_channel::ch3,
                                   .pin = stm32f1::pb10,
                                   .remaps = 0b1100 };
  /// CH4 on PB11 (TIM2_REMAP = 0b10 or 0b11)
  static constexpr timer_pin pb11{ .timer = peripheral::timer2,
                                   .channel = timer_channel::ch4,
                                   .pin = stm32f1::pb11,
                                   .remaps = 0b1100 };
};

/// TIM3's channel pins (RM0008 Tables 43 to 46)
export struct timer3
{
  /// CH1 on PA6 (TIM3_REMAP = 0b00)
  static constexpr timer_pin pa6{ .timer = peripheral::timer3,
                                  .channel = timer_channel::ch1,
                                  .pin = stm32f1::pa6,
                                  .remaps = 0b0001 };
  /// CH2 on PA7 (TIM3_REMAP = 0b00)
  static constexpr timer_pin pa7{ .timer = peripheral::timer3,
                                  .channel = timer_channel::ch2,
                                  .pin = stm32f1::pa7,
                                  .remaps = 0b0001 };
  /// CH3 on PB0 (TIM3_REMAP = 0b00 or 0b10)
  static constexpr timer_pin pb0{ .timer = peripheral::timer3,
                                  .channel = timer_channel::ch3,
                                  .pin = stm32f1::pb0,
                                  .remaps = 0b0101 };
  /// CH4 on PB1 (TIM3_REMAP = 0b00 or 0b10)
  static constexpr timer_pin pb1{ .timer = peripheral::timer3,
                                  .channel = timer_channel::ch4,
                                  .pin = stm32f1::pb1,
                                  .remaps = 0b0101 };
  /// CH1 on PB4 (TIM3_REMAP = 0b10; a JTAG pin)
  static constexpr timer_pin pb4{ .timer = peripheral::timer3,
                                  .channel = timer_channel::ch1,
                                  .pin = stm32f1::pb4,
                                  .remaps = 0b0100 };
  /// CH2 on PB5 (TIM3_REMAP = 0b10)
  static constexpr timer_pin pb5{ .timer = peripheral::timer3,
                                  .channel = timer_channel::ch2,
                                  .pin = stm32f1::pb5,
                                  .remaps = 0b0100 };
  /// CH1 on PC6 (TIM3_REMAP = 0b11; 64-pin and larger packages)
  static constexpr timer_pin pc6{ .timer = peripheral::timer3,
                                  .channel = timer_channel::ch1,
                                  .pin = stm32f1::pc6,
                                  .remaps = 0b1000 };
  /// CH2 on PC7 (TIM3_REMAP = 0b11; 64-pin and larger packages)
  static constexpr timer_pin pc7{ .timer = peripheral::timer3,
                                  .channel = timer_channel::ch2,
                                  .pin = stm32f1::pc7,
                                  .remaps = 0b1000 };
  /// CH3 on PC8 (TIM3_REMAP = 0b11; 64-pin and larger packages)
  static constexpr timer_pin pc8{ .timer = peripheral::timer3,
                                  .channel = timer_channel::ch3,
                                  .pin = stm32f1::pc8,
                                  .remaps = 0b1000 };
  /// CH4 on PC9 (TIM3_REMAP = 0b11; 64-pin and larger packages)
  static constexpr timer_pin pc9{ .timer = peripheral::timer3,
                                  .channel = timer_channel::ch4,
                                  .pin = stm32f1::pc9,
                                  .remaps = 0b1000 };
};

/// TIM4's channel pins (RM0008 Tables 43 to 46)
export struct timer4
{
  /// CH1 on PB6 (TIM4_REMAP = 0b0)
  static constexpr timer_pin pb6{ .timer = peripheral::timer4,
                                  .channel = timer_channel::ch1,
                                  .pin = stm32f1::pb6,
                                  .remaps = 0b0001 };
  /// CH2 on PB7 (TIM4_REMAP = 0b0)
  static constexpr timer_pin pb7{ .timer = peripheral::timer4,
                                  .channel = timer_channel::ch2,
                                  .pin = stm32f1::pb7,
                                  .remaps = 0b0001 };
  /// CH3 on PB8 (TIM4_REMAP = 0b0)
  static constexpr timer_pin pb8{ .timer = peripheral::timer4,
                                  .channel = timer_channel::ch3,
                                  .pin = stm32f1::pb8,
                                  .remaps = 0b0001 };
  /// CH4 on PB9 (TIM4_REMAP = 0b0)
  static constexpr timer_pin pb9{ .timer = peripheral::timer4,
                                  .channel = timer_channel::ch4,
                                  .pin = stm32f1::pb9,
                                  .remaps = 0b0001 };
  /// CH1 on PD12 (TIM4_REMAP = 0b1; 100- and 144-pin packages)
  static constexpr timer_pin pd12{ .timer = peripheral::timer4,
                                   .channel = timer_channel::ch1,
                                   .pin = stm32f1::pd12,
                                   .remaps = 0b0010 };
  /// CH2 on PD13 (TIM4_REMAP = 0b1; 100- and 144-pin packages)
  static constexpr timer_pin pd13{ .timer = peripheral::timer4,
                                   .channel = timer_channel::ch2,
                                   .pin = stm32f1::pd13,
                                   .remaps = 0b0010 };
  /// CH3 on PD14 (TIM4_REMAP = 0b1; 100- and 144-pin packages)
  static constexpr timer_pin pd14{ .timer = peripheral::timer4,
                                   .channel = timer_channel::ch3,
                                   .pin = stm32f1::pd14,
                                   .remaps = 0b0010 };
  /// CH4 on PD15 (TIM4_REMAP = 0b1; 100- and 144-pin packages)
  static constexpr timer_pin pd15{ .timer = peripheral::timer4,
                                   .channel = timer_channel::ch4,
                                   .pin = stm32f1::pd15,
                                   .remaps = 0b0010 };
};

/// TIM5's channel pins (RM0008 Tables 43 to 46)
export struct timer5
{
  /// CH1 on PA0 (high-density and larger parts)
  static constexpr timer_pin pa0{ .timer = peripheral::timer5,
                                  .channel = timer_channel::ch1,
                                  .pin = stm32f1::pa0,
                                  .remaps = 0b0001 };
  /// CH2 on PA1 (high-density and larger parts)
  static constexpr timer_pin pa1{ .timer = peripheral::timer5,
                                  .channel = timer_channel::ch2,
                                  .pin = stm32f1::pa1,
                                  .remaps = 0b0001 };
  /// CH3 on PA2 (high-density and larger parts)
  static constexpr timer_pin pa2{ .timer = peripheral::timer5,
                                  .channel = timer_channel::ch3,
                                  .pin = stm32f1::pa2,
                                  .remaps = 0b0001 };
  /// CH4 on PA3 (high-density and larger parts)
  static constexpr timer_pin pa3{ .timer = peripheral::timer5,
                                  .channel = timer_channel::ch4,
                                  .pin = stm32f1::pa3,
                                  .remaps = 0b0001 };
};

/// TIM8's channel pins (RM0008 Tables 43 to 46)
export struct timer8
{
  /// CH1 on PC6 (high-density and larger parts)
  static constexpr timer_pin pc6{ .timer = peripheral::timer8,
                                  .channel = timer_channel::ch1,
                                  .pin = stm32f1::pc6,
                                  .remaps = 0b0001 };
  /// CH2 on PC7 (high-density and larger parts)
  static constexpr timer_pin pc7{ .timer = peripheral::timer8,
                                  .channel = timer_channel::ch2,
                                  .pin = stm32f1::pc7,
                                  .remaps = 0b0001 };
  /// CH3 on PC8 (high-density and larger parts)
  static constexpr timer_pin pc8{ .timer = peripheral::timer8,
                                  .channel = timer_channel::ch3,
                                  .pin = stm32f1::pc8,
                                  .remaps = 0b0001 };
  /// CH4 on PC9 (high-density and larger parts)
  static constexpr timer_pin pc9{ .timer = peripheral::timer8,
                                  .channel = timer_channel::ch4,
                                  .pin = stm32f1::pc9,
                                  .remaps = 0b0001 };
};

// ---- Shared by the timer drivers, not exported ----------------------------

/// Every timer pin, for the compile-time lookups and messages
constexpr std::array<timer_pin, 42> all_timer_pins{ {
  timer1::pa8,  timer1::pa9,  timer1::pa10, timer1::pa11, timer1::pe9,
  timer1::pe11, timer1::pe13, timer1::pe14, timer2::pa0,  timer2::pa1,
  timer2::pa2,  timer2::pa3,  timer2::pa15, timer2::pb3,  timer2::pb10,
  timer2::pb11, timer3::pa6,  timer3::pa7,  timer3::pb0,  timer3::pb1,
  timer3::pb4,  timer3::pb5,  timer3::pc6,  timer3::pc7,  timer3::pc8,
  timer3::pc9,  timer4::pb6,  timer4::pb7,  timer4::pb8,  timer4::pb9,
  timer4::pd12, timer4::pd13, timer4::pd14, timer4::pd15, timer5::pa0,
  timer5::pa1,  timer5::pa2,  timer5::pa3,  timer8::pc6,  timer8::pc7,
  timer8::pc8,  timer8::pc9,
} };

/**
 * @brief Whether every pin is on the same timer
 *
 * @param p_pins - the pins
 * @return true - they share one timer
 */
template<usize Count>
constexpr bool same_timer(std::array<timer_pin, Count> const& p_pins)
{
  for (auto const& each : p_pins) {
    if (each.timer != p_pins[0].timer) {
      return false;
    }
  }
  return true;
}

/**
 * @brief The remaps that put every pin where it is listed
 *
 * @param p_pins - the pins
 * @return u8 - bit n set: remap value n fits all of them. 0 if none does.
 */
template<usize Count>
constexpr u8 common_remaps(std::array<timer_pin, Count> const& p_pins)
{
  u8 remaps = 0xFF;
  for (auto const& each : p_pins) {
    remaps = remaps & each.remaps;
  }
  return remaps;
}

/**
 * @brief The remap value to write: the lowest of `p_remaps`
 *
 * @param p_remaps - from `common_remaps()`, not 0
 * @return u8 - the value for the timer's remap field
 */
constexpr u8 first_remap(u8 p_remaps)
{
  return static_cast<u8>(std::countr_zero(p_remaps));
}

/**
 * @brief Whether a list of pins names any pin twice
 *
 * @param p_pins - the pins
 * @return true - two entries are the same pin
 */
template<usize Count>
constexpr bool has_duplicate_pins(std::array<timer_pin, Count> const& p_pins)
{
  for (usize first = 0; first < Count; first++) {
    for (usize second = first + 1; second < Count; second++) {
      if (p_pins[first].pin == p_pins[second].pin) {
        return true;
      }
    }
  }
  return false;
}

// The message builders below are consteval, so the std::string they use only
// ever exists while compiling: nothing here can reach the device.

/// A pin's name, such as "PA15", for a `static_assert` message
consteval std::string pin_name(pin p_pin)
{
  std::string name{ 'P', static_cast<char>(p_pin.port) };
  if (p_pin.pin >= 10) {
    name += '1';
  }
  name += static_cast<char>('0' + (p_pin.pin % 10));
  return name;
}

/// A timer's name in the reference manual, such as "TIM3"
consteval char const* timer_name(peripheral p_id)
{
  switch (p_id) {
    case peripheral::timer1:
      return "TIM1";
    case peripheral::timer2:
      return "TIM2";
    case peripheral::timer3:
      return "TIM3";
    case peripheral::timer4:
      return "TIM4";
    case peripheral::timer5:
      return "TIM5";
    case peripheral::timer6:
      return "TIM6";
    case peripheral::timer7:
      return "TIM7";
    case peripheral::timer8:
      return "TIM8";
    default:
      return "This peripheral";
  }
}

/**
 * @brief Why some pins don't fit a timer: every remap's pins it has instead
 *
 * Such as "TIM3 has these pins, CH1 to CH4, one remap per group: PA6 PA7 PB0
 * PB1 | PB4 PB5 PB0 PB1 | PC6 PC7 PC8 PC9. All of a pwm's pins must be in one
 * group." A remap with the same pins as an earlier one is left out.
 *
 * @param p_id - the timer
 * @param p_channels - how many channels the driver uses, from CH1: 1 to 4
 * @param p_rule - the sentence after the pins, which says how they must fit
 * @return std::string - the message
 */
consteval std::string timer_pins_message(peripheral p_id,
                                         usize p_channels,
                                         char const* p_rule)
{
  // Each remap value's pins, CH1 onward
  std::array<std::array<pin, 4>, 4> groups{};
  std::array<bool, 4> present{};
  for (auto const& each : all_timer_pins) {
    if (each.timer != p_id) {
      continue;
    }
    for (u8 remap = 0; remap < 4; remap++) {
      if ((each.remaps & (1U << remap)) != 0) {
        groups[remap][hal::value(each.channel)] = each.pin;
        present[remap] = true;
      }
    }
  }
  std::string text = timer_name(p_id);
  usize listed = 0;
  for (u8 remap = 0; remap < 4; remap++) {
    bool repeated = false;
    for (u8 earlier = 0; earlier < remap; earlier++) {
      bool same = present[earlier];
      for (usize index = 0; index < p_channels; index++) {
        same = same and (groups[earlier][index] == groups[remap][index]);
      }
      repeated = repeated or same;
    }
    if (not present[remap] or repeated) {
      continue;
    }
    if (listed == 0) {
      // Such as "CH1 and CH2" or "CH1 to CH4"
      text += " has these pins, CH1";
      text += (p_channels == 2) ? " and CH" : " to CH";
      text += static_cast<char>('0' + p_channels);
      text += ", one remap per group: ";
    } else {
      text += " | ";
    }
    for (usize index = 0; index < p_channels; index++) {
      if (index != 0) {
        text += ' ';
      }
      text += pin_name(groups[remap][index]);
    }
    listed++;
  }
  if (listed == 0) {
    text += " has no channel pins";
  } else {
    text += ". ";
    text += p_rule;
  }
  return text;
}

/**
 * @brief Why some pins don't fit together: they're on different timers
 *
 * Such as "These pins are on different timers: PB4 (TIM3) PA0 (TIM2)".
 *
 * @param p_pins - the pins
 * @return std::string - the message
 */
template<usize Count>
consteval std::string timers_message(std::array<timer_pin, Count> const& p_pins)
{
  std::string text = "These pins are on different timers:";
  for (auto const& each : p_pins) {
    text += ' ';
    text += pin_name(each.pin);
    text += " (";
    text += timer_name(each.timer);
    text += ')';
  }
  return text;
}

/**
 * @brief Why a channel's pin doesn't fit its driver: the pins it has instead
 *
 * Such as "PA6 isn't one of this pwm's pins: PB4 PB1".
 *
 * @param p_pin - the channel's pin
 * @param p_pins - the driver's pins
 * @return std::string - the message
 */
template<usize Count>
consteval std::string missing_pin_message(
  timer_pin p_pin,
  std::array<timer_pin, Count> const& p_pins)
{
  std::string text = pin_name(p_pin.pin) + " isn't one of this pwm's pins:";
  for (auto const& listed : p_pins) {
    text += ' ';
    text += pin_name(listed.pin);
  }
  return text;
}

/// Write a timer's remap field in AFIO MAPR. AFIO must be powered on.
void apply_timer_remap(peripheral p_id, u32 p_value);

/// Where a timer lives and which interrupt reports its updates
struct timer_route
{
  peripheral id;
  irq interrupt;
  std::uintptr_t address;
};

/// TIM1 to TIM8 (RM0008 section 3.3, memory map). TIM1 and TIM8 have their
/// own update interrupt; the others have one interrupt for everything.
constexpr std::array<timer_route, 8> timer_routes{ {
  { .id = peripheral::timer1,
    .interrupt = irq::tim1_up,
    .address = 0x4001'2C00 },
  { .id = peripheral::timer2, .interrupt = irq::tim2, .address = 0x4000'0000 },
  { .id = peripheral::timer3, .interrupt = irq::tim3, .address = 0x4000'0400 },
  { .id = peripheral::timer4, .interrupt = irq::tim4, .address = 0x4000'0800 },
  { .id = peripheral::timer5, .interrupt = irq::tim5, .address = 0x4000'0C00 },
  { .id = peripheral::timer6, .interrupt = irq::tim6, .address = 0x4000'1000 },
  { .id = peripheral::timer7, .interrupt = irq::tim7, .address = 0x4000'1400 },
  { .id = peripheral::timer8,
    .interrupt = irq::tim8_up,
    .address = 0x4001'3400 },
} };

/**
 * @brief A timer's capture/compare interrupt
 *
 * TIM1 and TIM8 have their own; on the others it is the update interrupt.
 *
 * @param p_index - the timer's index in `timer_routes`
 * @return irq - the interrupt
 */
constexpr irq timer_compare_interrupt(u8 p_index)
{
  switch (timer_routes[p_index].id) {
    case peripheral::timer1:
      return irq::tim1_cc;
    case peripheral::timer8:
      return irq::tim8_cc;
    default:
      return timer_routes[p_index].interrupt;
  }
}

/// Called from a timer's interrupt with the object it was routed with
using timer_handler = void (*)(void* p_object) noexcept;

/**
 * @brief Claim a timer, power it on and reset it
 *
 * @param p_id - the timer
 * @return u8 - the timer's index in `timer_routes`
 * @throws hal::operation_not_supported - if `p_id` isn't TIM1 to TIM8
 * @throws hal::device_or_resource_busy - if another driver has claimed it
 */
u8 claim_timer(peripheral p_id);

/**
 * @brief Stop routing the timer's update interrupt, power it off and release
 * it
 *
 * A driver that routed the capture/compare interrupt of TIM1 or TIM8, which
 * have their own, disables it first.
 */
void release_timer(u8 p_index) noexcept;

/// Send the timer's update interrupt to `p_handler(p_object)`, and enable it
void route_timer_interrupt(u8 p_index, timer_handler p_handler, void* p_object);

/**
 * @brief Send the timer's capture/compare interrupt to `p_handler(p_object)`,
 * and enable it
 *
 * See `timer_compare_interrupt()`.
 */
void route_timer_compare_interrupt(u8 p_index,
                                   timer_handler p_handler,
                                   void* p_object);

/// The timer's base address
void* timer_address(u8 p_index);

/// Two claimed timers chained by `claim_timer_pair()`
struct claimed_timer_pair
{
  /// The timer that counts the clock, as an index in `timer_routes`
  u8 low_index;
  /// The timer that counts the low timer's wraps
  u8 high_index;
  /// The high timer's trigger input (ITR0 to ITR3) wired to the low timer
  u8 trigger_input;
};

/**
 * @brief Claim both timers of a pair, power them on and reset them
 *
 * @throws hal::device_or_resource_busy - if another driver has claimed
 * either timer. Neither is claimed then.
 */
claimed_timer_pair claim_timer_pair(timer_pair p_pair);

// ---- Drivers ---------------------------------------------------------------

/**
 * @brief One STM32F1 timer, TIM1 to TIM8, as a `hal::timed_interrupt`
 *
 * Claims the whole timer: a timer that counts delays can't also run PWM or a
 * quadrature encoder, since those use the same counter.
 *
 * A periodic timer reloads in hardware, so it keeps its period exactly. One
 * period counts up to 65,536 * 65,536 timer clock cycles, about 59.6 s at
 * 72 MHz. A longer delay runs as several equal periods, counted by the update
 * interrupt. Each period rounds up to a whole tick, so a delay runs less than
 * one prescaled tick per period longer than asked, and never ends early.
 *
 * TIM5 to TIM8 exist only on high-density and larger parts, such as the
 * STM32F103ZG. On other parts, constructing them is undefined behavior.
 */
export class timer final : public hal::timed_interrupt
{
public:
  /**
   * @brief Claim a timer, power it on and route its update interrupt
   *
   * Leaves the timer stopped.
   *
   * @param p_id - the timer: `peripheral::timer1` to `peripheral::timer8`
   * @throws hal::operation_not_supported - if `p_id` isn't TIM1 to TIM8
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * timer
   */
  explicit timer(peripheral p_id);

  timer(timer const&) = delete;
  timer& operator=(timer const&) = delete;
  timer(timer&&) = delete;
  timer& operator=(timer&&) = delete;

  /// Stop the timer, disable its interrupt, power it off and release it
  ~timer();

private:
  /// Takes the index `claim_timer()` returned
  explicit timer(u8 p_index);

  static void handle_update(void* p_self) noexcept;

  bool driver_scheduled() override;
  void driver_schedule(hal::time_duration p_delay,
                       hal::timer_mode p_mode) override;
  void driver_cancel() noexcept override;
  void driver_on_expire(hal::timed_callback& p_callback) override;
  void driver_clear_expire() noexcept override;

  hal::hertz m_frequency;
  hal::stm32_generic::timer m_driver;
  hal::timed_callback* volatile m_callback = nullptr;
  u8 m_index;
};

/// Settings for a `timer_clock_16bit`
export struct timer_clock_16bit_settings
{
  /// The most update interrupts a second the clock may take. The clock picks
  /// the finest tick rate that stays at or under it.
  hal::hertz max_interrupt_rate = 20 * mp_units::si::hertz;
};

/**
 * @brief One STM32F1 timer, TIM1 to TIM8, as a 64-bit `hal::steady_clock`
 *
 * Claims the whole timer. Its 16-bit counter counts prescaled ticks, and the
 * update interrupt counts each wrap, so `uptime()` never needs to be called
 * on a schedule to keep the time right.
 *
 * Finer ticks mean more interrupts: the counter wraps `frequency() / 65,536`
 * times a second. The settings give the most interrupts a second the
 * application accepts, and the clock picks the finest tick that stays under
 * it. At a 72 MHz timer clock:
 *
 * | max_interrupt_rate | tick rate    | tick    | interrupts/s |
 * | ------------------ | ------------ | ------- | ------------ |
 * | 1,099 Hz or more   | 72 MHz       | 13.9 ns | 1,098.6      |
 * | 20 Hz (default)    | 1.309 MHz    | 0.76 us | 19.98        |
 * | 15 Hz              | 0.973 MHz    | 1.03 us | 14.85        |
 * | 1 Hz               | 65,514 Hz    | 15.3 us | 1.0          |
 *
 * The rate also bounds how long interrupts may stay masked: if they are
 * masked for longer than one wrap period (1 / the interrupt rate), a wrap is
 * lost and the clock falls behind by 65,536 ticks.
 *
 * `frequency()` reports the tick rate rounded down to a whole hertz, which
 * reads it less than 1 Hz low: under 16 ppm at 65 kHz, and under 1 ppm at
 * 1 MHz or more.
 *
 * TIM5 to TIM8 exist only on high-density and larger parts, such as the
 * STM32F103ZG. On other parts, constructing them is undefined behavior.
 */
export class timer_clock_16bit final : public hal::steady_clock
{
public:
  /**
   * @brief Claim a timer, power it on and start it counting
   *
   * @param p_id - the timer: `peripheral::timer1` to `peripheral::timer8`
   * @param p_settings - the most interrupts a second to accept. A rate too low
   * to reach, 0 Hz included, gets the fewest: one wrap every 59.6 s at 72 MHz.
   * @throws hal::operation_not_supported - if `p_id` isn't TIM1 to TIM8
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * timer
   */
  explicit timer_clock_16bit(peripheral p_id,
                             timer_clock_16bit_settings const& p_settings = {});

  timer_clock_16bit(timer_clock_16bit const&) = delete;
  timer_clock_16bit& operator=(timer_clock_16bit const&) = delete;
  timer_clock_16bit(timer_clock_16bit&&) = delete;
  timer_clock_16bit& operator=(timer_clock_16bit&&) = delete;

  /// Stop the timer, disable its interrupt, power it off and release it
  ~timer_clock_16bit();

private:
  /// Takes the index `claim_timer()` returned
  timer_clock_16bit(u8 p_index, timer_clock_16bit_settings const& p_settings);

  static void handle_update(void* p_self) noexcept;

  hal::hertz driver_frequency() override;
  u64 driver_uptime() override;

  hal::stm32_generic::free_running_counter m_counter;
  u8 m_index;
};

/**
 * @brief Two STM32F1 timers chained into a 64-bit `hal::steady_clock`
 *
 * Claims both timers. The low timer counts every timer clock cycle and the
 * high timer counts its wraps in hardware, so together they count 32 bits at
 * the full timer clock: 13.9 ns ticks at 72 MHz. Only the 32-bit count's wraps
 * raise an interrupt, once every 59.6 s at 72 MHz, which extends it to 64
 * bits. `uptime()` stays right however rarely it is called, and interrupts may
 * stay masked for up to one wrap, 59.6 s at 72 MHz.
 *
 * The pair must be one whose timers are wired to chain: see `timer_pair`.
 */
export class chained_32bit_timer_clock final : public hal::steady_clock
{
public:
  /**
   * @brief Claim two timers, chain them and start them counting
   *
   * @param p_pair - the two timers
   * @throws hal::device_or_resource_busy - if another driver has claimed
   * either timer
   */
  explicit chained_32bit_timer_clock(timer_pair p_pair);

  chained_32bit_timer_clock(chained_32bit_timer_clock const&) = delete;
  chained_32bit_timer_clock& operator=(chained_32bit_timer_clock const&) =
    delete;
  chained_32bit_timer_clock(chained_32bit_timer_clock&&) = delete;
  chained_32bit_timer_clock& operator=(chained_32bit_timer_clock&&) = delete;

  /// Stop both timers, disable the interrupt, power them off and release them
  ~chained_32bit_timer_clock();

private:
  explicit chained_32bit_timer_clock(claimed_timer_pair p_pair);

  static void handle_update(void* p_self) noexcept;

  hal::hertz driver_frequency() override;
  u64 driver_uptime() override;

  hal::stm32_generic::chained_counter m_counter;
  u8 m_low_index;
  u8 m_high_index;
};
}  // namespace hal::stm32f1
