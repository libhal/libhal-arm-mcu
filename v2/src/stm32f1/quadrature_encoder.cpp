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
#include <type_traits>

module hal.arm_mcu.stm32f1;

import hal;
import hal.util;
import hal.arm_mcu.cortex_m;
import hal.arm_mcu.stm32_generic;

import :constants;
import :pin;
import :power;
import :timer;
import :quadrature_encoder;

namespace hal::stm32f1 {
namespace {
// Every alias names a pair the driver accepts: instantiating each one, as
// is_constructible_v does, runs its pin checks.
static_assert(std::is_constructible_v<timer1_pa8_pa9_encoder, u32>);
static_assert(std::is_constructible_v<timer1_pe9_pe11_encoder, u32>);
static_assert(std::is_constructible_v<timer2_pa0_pa1_encoder, u32>);
static_assert(std::is_constructible_v<timer2_pa15_pb3_encoder, u32>);
static_assert(std::is_constructible_v<timer3_pa6_pa7_encoder, u32>);
static_assert(std::is_constructible_v<timer3_pb4_pb5_encoder, u32>);
static_assert(std::is_constructible_v<timer3_pc6_pc7_encoder, u32>);
static_assert(std::is_constructible_v<timer4_pb6_pb7_encoder, u32>);
static_assert(std::is_constructible_v<timer4_pd12_pd13_encoder, u32>);
static_assert(std::is_constructible_v<timer5_pa0_pa1_encoder, u32>);
static_assert(std::is_constructible_v<timer8_pc6_pc7_encoder, u32>);

/// @throws hal::argument_out_of_domain - if it is 0, or its counts don't fit
u32 counts_per_revolution(u32 p_pulses_per_revolution)
{
  // Encoder mode 3 counts both edges of both outputs: four per pulse
  constexpr u32 most_pulses = 0xFFFF'FFFFU / 4U;
  if ((p_pulses_per_revolution == 0) or
      (p_pulses_per_revolution > most_pulses)) {
    throw hal::argument_out_of_domain(nullptr);
  }
  return p_pulses_per_revolution * 4U;
}

/**
 * @brief The CH1 and CH2 pins, checked free
 *
 * Runs before the timer is claimed, so nothing needs undoing.
 *
 * @throws hal::device_or_resource_busy - if either pin is claimed
 */
std::array<pin, 2> free_pins(std::array<timer_pin, 2> p_pins)
{
  if (is_pin_claimed(p_pins[0].pin) or is_pin_claimed(p_pins[1].pin)) {
    throw hal::device_or_resource_busy(nullptr);
  }
  return { p_pins[0].pin, p_pins[1].pin };
}
}  // namespace

quadrature_encoder_base::quadrature_encoder_base(
  u8 p_remap_value,
  std::array<timer_pin, 2> p_pins,
  u32 p_pulses_per_revolution)
  : m_counts_per_revolution(counts_per_revolution(p_pulses_per_revolution))
  , m_pins(free_pins(p_pins))
  // The last call that can throw, so nothing needs undoing after it
  , m_index(claim_timer(p_pins[0].timer))
  , m_counter(timer_address(m_index))
{
  // AFIO is shared, so it is powered on, never claimed.
  power_on(peripheral::afio);
  apply_timer_remap(timer_routes[m_index].id, p_remap_value);
  for (auto const& input : m_pins) {
    claim_pin(input);
    configure_pin(input, input_pull_up);
  }
  route_timer_compare_interrupt(m_index, &handle_update, this);
  m_counter.start();
}

quadrature_encoder_base::~quadrature_encoder_base()
{
  m_counter.stop();
  for (auto const& input : m_pins) {
    reset_pin(input);
    release_pin(input);
  }
  // TIM1 and TIM8 have a capture/compare interrupt of their own, which
  // release_timer() leaves alone
  cortex_m::disable_interrupt(timer_compare_interrupt(m_index));
  release_timer(m_index);
}

void quadrature_encoder_base::handle_update(void* p_self) noexcept
{
  static_cast<quadrature_encoder_base*>(p_self)->m_counter.update();
}

i64 quadrature_encoder_base::driver_read()
{
  return m_counter.count();
}

hal::rotation_scale quadrature_encoder_base::driver_scale()
{
  return { .counts = m_counts_per_revolution, .revolutions = 1 };
}
}  // namespace hal::stm32f1
