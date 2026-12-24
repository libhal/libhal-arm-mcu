// Copyright 2024 - 2025 Khalil Estell and the libhal contributors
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

export module hal.arm_mcu.stm32f1:power;

import std;

import hal;
import hal.arm_mcu.cortex_m;
import hal.util;

import :claim;
import :constants;

namespace hal::stm32f1::inline v2 {
/// @cond INTERNAL
/// Register map for the Reset and Clock Control (RCC) peripheral
struct reset_and_clock_control_t
{
  u32 volatile cr;
  u32 volatile cfgr;
  u32 volatile cir;
  u32 volatile apb2rstr;
  u32 volatile apb1rstr;
  u32 volatile ahbenr;
  u32 volatile apb2enr;
  u32 volatile apb1enr;
  u32 volatile bdcr;
  u32 volatile csr;
  u32 volatile ahbrstr;
  u32 volatile cfgr2;
};

constexpr uptr rcc_address = 0x40000000 + 0x20000 + 0x1000;

/// Reset and Clock Control (RCC) peripheral register
// NOLINTNEXTLINE(performance-no-int-to-ptr)
auto* rcc = reinterpret_cast<reset_and_clock_control_t*>(rcc_address);

/// Information about where a peripheral's enable/reset bit lives
struct rcc_register_info
{
  u32 volatile* reg;
  hal::bit_mask mask;
};

rcc_register_info get_enable_register_info(peripheral p_peripheral) noexcept
{
  auto const peripheral_value = hal::value(p_peripheral);
  auto const bus_number = peripheral_value / bus_id_offset;
  auto const mask = bit_mask::from(peripheral_value % bus_id_offset);
  switch (bus_number) {
    case 0:
      return { .reg = &rcc->ahbenr, .mask = mask };
    case 1:
      return { .reg = &rcc->apb1enr, .mask = mask };
    case 2:
      return { .reg = &rcc->apb2enr, .mask = mask };
    default:
      // Beyond the buses: there's no enable bit. Calling this for such a
      // peripheral is a bug in the caller, so it ends the program.
#if defined(__cpp_contracts)
      contract_assert(bus_number <= 2);
#endif
      std::terminate();
  }
}

rcc_register_info get_reset_register_info(peripheral p_peripheral) noexcept
{
  auto const peripheral_value = hal::value(p_peripheral);
  auto const bus_number = peripheral_value / bus_id_offset;
  auto const mask = bit_mask::from(peripheral_value % bus_id_offset);
  switch (bus_number) {
    case 0:
      return { .reg = &rcc->ahbrstr, .mask = mask };
    case 1:
      return { .reg = &rcc->apb1rstr, .mask = mask };
    case 2:
      return { .reg = &rcc->apb2rstr, .mask = mask };
    default:
      // Beyond the buses: there's no reset bit. Calling this for such a
      // peripheral is a bug in the caller, so it ends the program. Falling
      // through to APB2 would reset an unrelated peripheral.
#if defined(__cpp_contracts)
      contract_assert(bus_number <= 2);
#endif
      std::terminate();
  }
}

/// One bit per peripheral value, set while a driver has claimed the
/// peripheral. Indexed directly by the peripheral's value. Covers the
/// peripherals beyond the buses too, such as the independent watchdog, so
/// every claim goes through one map.
///
/// Indexed with `[]`, after checking the index: `test()`, `set()` and
/// `reset()` check it again and throw `std::out_of_range`, which drivers
/// mustn't throw.
constinit std::bitset<peripheral_count> claimed_peripherals{};

static_assert(hal::value(peripheral::independent_watchdog) < peripheral_count,
              "peripheral_count must cover every peripheral value");

/// @throws hal::argument_out_of_domain - if the value isn't a peripheral
std::size_t claim_index(peripheral p_peripheral)
{
  auto const index = hal::value(p_peripheral);
  if (index >= claimed_peripherals.size()) {
    throw hal::argument_out_of_domain(nullptr);
  }
  return index;
}

/// @endcond

/**
 * @brief Claim a peripheral for one driver's exclusive use
 *
 * Drivers that control an entire peripheral (a USART, SPI, I2C or CAN
 * controller, a timer) claim it when constructed and release it when
 * destroyed, so a second driver for the same peripheral is detected. Shared
 * peripherals, such as GPIO ports, AFIO and DMA1, are only powered on, never
 * claimed.
 *
 * Claims are tracked in software, not by reading the clock-enable bit, so a
 * peripheral a bootloader left powered on can still be claimed, and so can
 * peripherals that have no enable bit, such as the independent watchdog.
 *
 * @param p_peripheral - the peripheral to claim
 * @throws hal::device_or_resource_busy - if the peripheral is already claimed
 * @throws hal::argument_out_of_domain - if the value isn't a peripheral
 */
export void claim(peripheral p_peripheral)
{
  claim_or_throw(claimed_peripherals, claim_index(p_peripheral), nullptr);
}

/**
 * @brief Release a peripheral claimed with claim()
 *
 * Releasing a peripheral that isn't claimed does nothing.
 *
 * @param p_peripheral - the peripheral to release
 */
export void release(peripheral p_peripheral) noexcept
{
  auto const index = hal::value(p_peripheral);
  if (index < claimed_peripherals.size()) {
    // Clearing one bit rewrites the word that holds other claims
    hal::cortex_m::interrupt_mask_guard const masked;
    claimed_peripherals[index] = false;
  }
}

/**
 * @brief Check if a peripheral is claimed
 *
 * @param p_peripheral - the peripheral to check
 * @return true - a driver has claimed the peripheral
 * @return false - the peripheral is free, or the value isn't a peripheral
 */
export [[nodiscard]] bool is_claimed(peripheral p_peripheral) noexcept
{
  auto const index = hal::value(p_peripheral);
  return (index < claimed_peripherals.size()) and claimed_peripherals[index];
}

/**
 * @brief Power on the peripheral
 *
 * If the peripheral is already powered on, this does nothing. To detect two
 * drivers using the same peripheral, use claim().
 *
 * Ends the program for a peripheral without an enable bit, such as the
 * peripherals beyond the buses, or a value that isn't a peripheral. Calling
 * it for one is a bug in the caller, which nothing could recover from.
 *
 * @param p_peripheral - the peripheral to power on
 */
export void power_on(peripheral p_peripheral) noexcept
{
  auto const info = get_enable_register_info(p_peripheral);
  // Masked: drivers powering other peripherals change this register too
  hal::cortex_m::interrupt_mask_guard const masked;
  hal::bit_modify(*info.reg).set(info.mask);
}

/**
 * @brief Power off peripheral
 *
 * If the peripheral is already powered off, this does nothing. Like
 * power_on(), it ends the program for a peripheral without an enable bit.
 *
 * @param p_peripheral - the peripheral to power off
 */
export void power_off(peripheral p_peripheral) noexcept
{
  auto const info = get_enable_register_info(p_peripheral);
  hal::cortex_m::interrupt_mask_guard const masked;
  hal::bit_modify(*info.reg).clear(info.mask);
}

/**
 * @brief Check if the peripheral is powered on
 *
 * Like power_on(), it ends the program for a peripheral without an enable
 * bit.
 *
 * @param p_peripheral - the peripheral to check
 * @return true - peripheral is on
 * @return false - peripheral is off
 */
export [[nodiscard]] bool is_on(peripheral p_peripheral) noexcept
{
  auto const info = get_enable_register_info(p_peripheral);
  return hal::bit_extract(info.mask, *info.reg);
}

/**
 * @brief Resets the peripheral
 *
 * This will reset all the peripheral's registers to their reset/default
 * values.
 *
 * Ends the program for a peripheral without a reset bit, such as the
 * peripherals beyond the buses, or a value that isn't a peripheral. Calling
 * it for one is a bug in the caller, which nothing could recover from.
 *
 * @param p_peripheral - the peripheral to reset
 */
export void reset_peripheral(peripheral p_peripheral) noexcept
{
  auto const info = get_reset_register_info(p_peripheral);
  hal::cortex_m::interrupt_mask_guard const masked;
  hal::bit_modify(*info.reg).set(info.mask);
  hal::bit_modify(*info.reg).clear(info.mask);
}
}  // namespace hal::stm32f1::inline v2
