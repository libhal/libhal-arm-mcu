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
#include <cstdint>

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

// ---- Shared by the timer drivers, not exported ----------------------------

/// A timer's channel pins for one AFIO remap, and the value for its MAPR field
struct timer_pin_set
{
  peripheral id;
  u8 remap_value;
  std::array<pin, 4> channels;
};

/**
 * @brief Every timer's channel pins, by remap (RM0008 Tables 43 to 46)
 *
 * The first set of a timer with all the pins someone asks for is the one used,
 * so each timer's sets go from no remap to full remap. TIM1's partial remap is
 * left out: it moves only ETR, BKIN and the complementary outputs, so its CH1
 * to CH4 pins are the same as with no remap.
 */
constexpr std::array<timer_pin_set, 13> timer_pin_sets{ {
  { .id = peripheral::timer1,
    .remap_value = 0b00,
    .channels = { pa8, pa9, pa10, pa11 } },
  { .id = peripheral::timer1,
    .remap_value = 0b11,
    .channels = { pe9, pe11, pe13, pe14 } },
  { .id = peripheral::timer2,
    .remap_value = 0b00,
    .channels = { pa0, pa1, pa2, pa3 } },
  { .id = peripheral::timer2,
    .remap_value = 0b01,
    .channels = { pa15, pb3, pa2, pa3 } },
  { .id = peripheral::timer2,
    .remap_value = 0b10,
    .channels = { pa0, pa1, pb10, pb11 } },
  { .id = peripheral::timer2,
    .remap_value = 0b11,
    .channels = { pa15, pb3, pb10, pb11 } },
  { .id = peripheral::timer3,
    .remap_value = 0b00,
    .channels = { pa6, pa7, pb0, pb1 } },
  { .id = peripheral::timer3,
    .remap_value = 0b10,
    .channels = { pb4, pb5, pb0, pb1 } },
  { .id = peripheral::timer3,
    .remap_value = 0b11,
    .channels = { pc6, pc7, pc8, pc9 } },
  { .id = peripheral::timer4,
    .remap_value = 0b0,
    .channels = { pb6, pb7, pb8, pb9 } },
  { .id = peripheral::timer4,
    .remap_value = 0b1,
    .channels = { pd12, pd13, pd14, pd15 } },
  { .id = peripheral::timer5,
    .remap_value = 0,
    .channels = { pa0, pa1, pa2, pa3 } },
  { .id = peripheral::timer8,
    .remap_value = 0,
    .channels = { pc6, pc7, pc8, pc9 } },
} };

/**
 * @brief The index of the first set of a timer's channel pins with all of
 * `p_pins`
 *
 * @param p_id - the timer
 * @param p_pins - the pins, in any order
 * @return usize - the index into `timer_pin_sets`, or its size if no set of
 * the timer has every pin
 */
template<usize Count>
constexpr usize find_timer_pin_set(peripheral p_id,
                                   std::array<pin, Count> const& p_pins)
{
  for (usize index = 0; index < timer_pin_sets.size(); index++) {
    auto const& set = timer_pin_sets[index];
    if (set.id != p_id) {
      continue;
    }
    bool has_all = true;
    for (auto const& wanted : p_pins) {
      bool found = false;
      for (auto const& channel_pin : set.channels) {
        found = found or (channel_pin == wanted);
      }
      has_all = has_all and found;
    }
    if (has_all) {
      return index;
    }
  }
  return timer_pin_sets.size();
}

/**
 * @brief Whether a list of pins names any pin twice
 *
 * @param p_pins - the pins
 * @return true - two entries are the same pin
 */
template<usize Count>
constexpr bool has_duplicate_pins(std::array<pin, Count> const& p_pins)
{
  for (usize first = 0; first < Count; first++) {
    for (usize second = first + 1; second < Count; second++) {
      if (p_pins[first] == p_pins[second]) {
        return true;
      }
    }
  }
  return false;
}

/**
 * @brief The index of the first set of a timer's channel pins with `p_a` on
 * CH1 and `p_b` on CH2
 *
 * @param p_id - the timer
 * @param p_a - the CH1 pin
 * @param p_b - the CH2 pin
 * @return usize - the index into `timer_pin_sets`, or its size if no set of
 * the timer has them
 */
constexpr usize find_encoder_pin_set(peripheral p_id, pin p_a, pin p_b)
{
  for (usize index = 0; index < timer_pin_sets.size(); index++) {
    auto const& set = timer_pin_sets[index];
    if ((set.id == p_id) and (set.channels[0] == p_a) and
        (set.channels[1] == p_b)) {
      return index;
    }
  }
  return timer_pin_sets.size();
}

/// Text built at compile time, for a `static_assert` message
class compile_time_text
{
public:
  /// Add text, cutting it off when the buffer is full
  constexpr void append(char const* p_text)
  {
    while ((*p_text != '\0') and (m_length < m_characters.size())) {
      m_characters[m_length] = *p_text;
      m_length++;
      p_text++;
    }
  }

  /// Add a pin's name, such as "PA15"
  constexpr void append(pin p_pin)
  {
    std::array<char, 5> name{ 'P', static_cast<char>(p_pin.port) };
    if (p_pin.pin < 10) {
      name[2] = static_cast<char>('0' + p_pin.pin);
    } else {
      name[2] = '1';
      name[3] = static_cast<char>('0' + (p_pin.pin - 10));
    }
    append(name.data());
  }

  /// The number of characters, for `static_assert`
  [[nodiscard]] constexpr usize size() const
  {
    return m_length;
  }

  /// The characters, for `static_assert`
  [[nodiscard]] constexpr char const* data() const
  {
    return m_characters.data();
  }

private:
  std::array<char, 256> m_characters{};
  usize m_length = 0;
};

/// A timer's name in the reference manual, such as "TIM3"
constexpr char const* timer_name(peripheral p_id)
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
 * @return compile_time_text - the message
 */
consteval compile_time_text timer_pins_message(peripheral p_id,
                                               usize p_channels,
                                               char const* p_rule)
{
  compile_time_text text;
  text.append(timer_name(p_id));
  usize groups = 0;
  for (usize set_index = 0; set_index < timer_pin_sets.size(); set_index++) {
    auto const& set = timer_pin_sets[set_index];
    bool repeated = false;
    for (usize earlier = 0; earlier < set_index; earlier++) {
      auto const& other = timer_pin_sets[earlier];
      bool same = (other.id == p_id);
      for (usize index = 0; index < p_channels; index++) {
        same = same and (other.channels[index] == set.channels[index]);
      }
      repeated = repeated or same;
    }
    if ((set.id != p_id) or repeated) {
      continue;
    }
    if (groups == 0) {
      // Such as "CH1 and CH2" or "CH1 to CH4"
      std::array<char, 2> const last{ static_cast<char>('0' + p_channels) };
      text.append(" has these pins, CH1");
      text.append((p_channels == 2) ? " and CH" : " to CH");
      text.append(last.data());
      text.append(", one remap per group: ");
    } else {
      text.append(" | ");
    }
    for (usize index = 0; index < p_channels; index++) {
      if (index != 0) {
        text.append(" ");
      }
      text.append(set.channels[index]);
    }
    groups++;
  }
  if (groups == 0) {
    text.append(" has no channel pins");
  } else {
    text.append(". ");
    text.append(p_rule);
  }
  return text;
}

/**
 * @brief Why a channel's pin doesn't fit its timer: the pins it has instead
 *
 * Such as "PA6 isn't one of this pwm's pins: PB4 PB1".
 *
 * @param p_pin - the channel's pin
 * @param p_pins - the pwm's pins
 * @return compile_time_text - the message
 */
template<usize Count>
consteval compile_time_text missing_pin_message(
  pin p_pin,
  std::array<pin, Count> const& p_pins)
{
  compile_time_text text;
  text.append(p_pin);
  text.append(" isn't one of this pwm's pins:");
  for (auto const& listed : p_pins) {
    text.append(" ");
    text.append(listed);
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
