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

module hal.arm_mcu.stm32f1;

import hal;
import hal.util;
import hal.arm_mcu.stm32_generic;

import :constants;
import :clock;
import :pin;
import :power;
import :timer;
import :pwm;

namespace hal::stm32f1 {
namespace {
hal::stm32_generic::pwm_period period_for(peripheral p_id,
                                          hal::hertz p_frequency)
{
  return hal::stm32_generic::pwm_periods(
    { .clock_hz =
        stm32f1::frequency(p_id).numerical_value_in(mp_units::si::hertz),
      .frequency_hz = p_frequency.numerical_value_in(mp_units::si::hertz) });
}

/**
 * @brief The pins, checked free
 *
 * Runs before the timer is claimed, so nothing needs undoing.
 *
 * @throws hal::device_or_resource_busy - if any pin is claimed
 */
std::span<timer_pin const> free_pins(std::span<timer_pin const> p_pins)
{
  for (auto const& each : p_pins) {
    if (is_pin_claimed(each.pin)) {
      throw hal::device_or_resource_busy(nullptr);
    }
  }
  return p_pins;
}
}  // namespace

pwm_base::pwm_base(u8 p_remap_value,
                   std::span<timer_pin const> p_pins,
                   pwm_settings const& p_settings)
  // Braces, so the pins are checked before the timer is claimed: a braced
  // list runs left to right. claim_timer() is the last call that can throw,
  // so nothing needs undoing after it.
  : pwm_base{ free_pins(p_pins), claim_timer(p_pins[0].timer), p_settings }
{
  // AFIO is shared, so it is powered on, never claimed. No pin is an output
  // yet, so the remap can follow the counter's start.
  power_on(peripheral::afio);
  apply_timer_remap(m_pins[0].timer, p_remap_value);
  for (auto const& each : m_pins) {
    claim_pin(each.pin);
    configure_pin(each.pin, push_pull_alternative_output);
    m_driver.enable(each.channel);
  }
}

pwm_base::pwm_base(std::span<timer_pin const> p_pins,
                   u8 p_index,
                   pwm_settings const& p_settings)
  : m_driver(timer_address(p_index))
  , m_pins(p_pins)
  , m_index(p_index)
{
  auto const id = timer_routes[m_index].id;
  m_driver.start(period_for(id, p_settings.frequency));
  if ((id == peripheral::timer1) or (id == peripheral::timer8)) {
    m_driver.enable_main_output();
  }
}

pwm_base::~pwm_base()
{
  m_driver.stop();
  for (auto const& each : m_pins) {
    reset_pin(each.pin);
    release_pin(each.pin);
  }
  release_timer(m_index);
}

u8 pwm_base::driver_channel_count()
{
  // NOTE: Safe to cast without narrowing: a timer has 4 channels.
  return static_cast<u8>(m_pins.size());
}

void pwm_base::driver_frequency(hal::hertz p_frequency)
{
  auto const period = period_for(m_pins[0].timer, p_frequency);
  // Held, so the new period and every channel's new compare value take
  // effect together: an update between them would run one period with the
  // new period and old compare values
  m_driver.hold_updates();
  m_driver.period(period);
  // Keep each duty cycle at the new number of steps
  for (usize index = 0; index < m_pins.size(); index++) {
    m_driver.compare(
      m_pins[index].channel,
      hal::stm32_generic::pwm_compare(m_duty_cycles[index], period.reload));
  }
  m_driver.resume_updates();
}

hal::hertz pwm_base::driver_read_frequency()
{
  // From the registers, rounded to the nearest hertz: 50 Hz at 72 MHz is
  // 49.9997 Hz, which rounding down would report as 49.
  auto const period = m_driver.read_period();
  // Fits a u32: at most 65,536 * 65,535 = 4,294,901,760
  auto const hertz = hal::divide<hal::rounding::round, u32>(
    { .num = stm32f1::frequency(m_pins[0].timer)
               .numerical_value_in(mp_units::si::hertz),
      .den = period.prescaler * period.reload });
  return hertz * mp_units::si::hertz;
}

void pwm_base::driver_duty_cycle(u8 p_channel, upercent16 p_duty_cycle)
{
  m_duty_cycles[p_channel] = p_duty_cycle.value();
  m_driver.compare(m_pins[p_channel].channel,
                   hal::stm32_generic::pwm_compare(
                     p_duty_cycle.value(), m_driver.read_period().reload));
}

void pwm_base::driver_duty_cycles(u8 p_first,
                                  std::span<upercent16 const> p_duty_cycles)
{
  auto const reload = m_driver.read_period().reload;
  // Held, so every channel's new compare value takes effect in the same
  // period
  m_driver.hold_updates();
  for (usize index = 0; index < p_duty_cycles.size(); index++) {
    auto const channel = p_first + index;
    auto const duty_cycle = p_duty_cycles[index].value();
    m_duty_cycles[channel] = duty_cycle;
    m_driver.compare(m_pins[channel].channel,
                     hal::stm32_generic::pwm_compare(duty_cycle, reload));
  }
  m_driver.resume_updates();
}
}  // namespace hal::stm32f1
