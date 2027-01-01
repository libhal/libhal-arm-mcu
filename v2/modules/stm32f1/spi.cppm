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

export module hal.arm_mcu.stm32f1:spi;

import std;

import hal;
import hal.util;
import hal.arm_mcu.stm32_generic;

import :constants;
import :dma;

namespace hal::stm32f1::inline v2 {

/**
 * @brief STM32F1 SPI bus that polls every byte
 *
 * Owns one of the STM32F1's SPI hardware blocks and its clock, CIPO and COPI
 * pins, and keeps it powered for as long as it lives. Only `spi1`, `spi2`,
 * and `spi3` are supported.
 *
 * A transfer spins on the peripheral's status flags until it finishes, so it
 * needs no interrupts, no DMA channels and no waiter, but keeps the CPU busy
 * for the whole transfer. For long transfers, such as a display buffer,
 * consider `hal::stm32f1::dma_spi`.
 *
 * It has no chip select. To share the bus between devices, give it to a
 * `hal::spi_bus_manager` and construct a `hal::spi_bus_channel` per device.
 * Built inside the manager from a factory, the bus can't be used behind the
 * manager's back:
 *
 * ```cpp
 * static hal::no_op_lock single_context;
 * static hal::spi_bus_manager spi1(
 *   [] { return hal::stm32f1::polled_spi(hal::stm32f1::peripheral::spi1); },
 *   single_context);
 * static hal::stm32f1::output_pin flash_select({ .port = 'A', .pin = 4 });
 * static hal::spi_bus_channel flash(spi1, flash_select);
 * ```
 *
 * The peripheral's hardware chip select (NSS) is left unused.
 */
export class polled_spi final : public hal::raw_spi_bus
{
public:
  /**
   * @brief Claim an SPI peripheral and its pins, power it on, and reset it
   *
   * Claims and configures the clock, CIPO and COPI pins: PA5, PA6, PA7 for
   * `spi1`, PB13, PB14, PB15 for `spi2`, and PB3, PB4, PB5 for `spi3`. Using
   * `spi3` releases those pins from JTAG.
   *
   * The peripheral is powered off and released, and its pins are reset and
   * released, when the bus is destroyed.
   *
   * @param p_id - which SPI peripheral to use. Must be `spi1`, `spi2`, or
   * `spi3`.
   * @throws hal::operation_not_supported - if `p_id` is not `spi1`, `spi2`,
   * or `spi3`.
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * peripheral or one of its pins.
   */
  explicit polled_spi(peripheral p_id);

  polled_spi(polled_spi const&) = delete;
  polled_spi& operator=(polled_spi const&) = delete;
  polled_spi(polled_spi&&) = delete;
  polled_spi& operator=(polled_spi&&) = delete;

  /// Power off the peripheral and release its pins
  ~polled_spi();

private:
  void driver_configure(hal::spi_settings const& p_settings) override;
  hal::hertz driver_clock_rate(hal::spi_settings const& p_settings) override;
  void driver_transfer(mem::scatter_span<hal::byte const> p_data_out,
                       mem::scatter_span<hal::byte> p_data_in,
                       hal::byte p_filler) override;

  peripheral m_id;
  hal::stm32_generic::spi m_driver;
};

/**
 * @brief STM32F1 SPI bus that moves its bytes by DMA
 *
 * Like `hal::stm32f1::polled_spi`, but the bytes of a transfer move by DMA
 * while the calling context sleeps on its waiter, so a waiter provider must be
 * installed (see `hal::current_waiter()`) and transfers can't run inside an
 * interrupt.
 *
 * It claims both of the peripheral's DMA channels for as long as it lives, so
 * another driver can't have them, and construction throws if one already
 * does. Use `hal::stm32f1::polled_spi` in that case.
 *
 * | Peripheral | Transmit, receive | Taken by |
 * | --- | --- | --- |
 * | `spi1` | DMA1 channels 3, 2 | `usart3` |
 * | `spi2` | DMA1 channels 5, 4 | `usart1`, `dma_i2c` on `i2c2` |
 * | `spi3` | DMA2 channels 2, 1 | |
 *
 * `hal::stm32f1::dma_channel::try_claim_any()` takes the first free channel, so
 * call it after constructing this.
 *
 * ```cpp
 * static hal::no_op_lock single_context;
 * static hal::spi_bus_manager spi1(
 *   [] { return hal::stm32f1::dma_spi(hal::stm32f1::peripheral::spi1); },
 *   single_context);
 * ```
 */
export class dma_spi final : public hal::raw_spi_bus
{
public:
  /**
   * @brief Claim an SPI peripheral, its pins and its DMA channels, power it
   * on, and reset it
   *
   * See `polled_spi::polled_spi()` for the pins.
   *
   * @param p_id - which SPI peripheral to use. Must be `spi1`, `spi2`, or
   * `spi3`.
   * @throws hal::operation_not_supported - if `p_id` is not `spi1`, `spi2`,
   * or `spi3`.
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * peripheral, one of its pins, or one of its DMA channels.
   */
  explicit dma_spi(peripheral p_id);

  dma_spi(dma_spi const&) = delete;
  dma_spi& operator=(dma_spi const&) = delete;
  dma_spi(dma_spi&&) = delete;
  dma_spi& operator=(dma_spi&&) = delete;

  /// Power off the peripheral, and release its pins and DMA channels
  ~dma_spi();

private:
  void driver_configure(hal::spi_settings const& p_settings) override;
  hal::hertz driver_clock_rate(hal::spi_settings const& p_settings) override;
  /// @throws hal::io_error - if a DMA transfer fails
  void driver_transfer(mem::scatter_span<hal::byte const> p_data_out,
                       mem::scatter_span<hal::byte> p_data_in,
                       hal::byte p_filler) override;

  // Claimed first, so construction fails before touching the peripheral if
  // another driver holds them.
  dma_channel m_transmit;
  dma_channel m_receive;
  peripheral m_id;
  hal::stm32_generic::spi m_driver;
};
}  // namespace hal::stm32f1::inline v2
