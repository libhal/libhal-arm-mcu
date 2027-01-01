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

export module hal.arm_mcu.stm32f1:usart;

import std;

import hal;
import hal.util;
import hal.arm_mcu.stm32_generic;

import :constants;
import :pin;
import :dma;

namespace hal::stm32f1::inline v2 {

/**
 * @brief The serial port of an STM32F1 USART peripheral
 *
 * Claims the USART, its TX/RX pins, and its receive DMA channel, and keeps
 * the USART powered for as long as the object lives. Only `usart1`, `usart2`,
 * and `usart3` are supported. `uart4` and `uart5` use a different pin/DMA
 * mapping that is not yet implemented by this driver.
 *
 * Writes block until every byte is sent. Received bytes are written into the
 * receive buffer by DMA without any CPU involvement. `receive_count()`
 * counts every byte DMA has written, using the DMA channel's transfer
 * complete interrupt to count laps of the buffer.
 *
 * To run a callback when bytes arrive, construct a `usart::interrupt` from it.
 *
 * ```cpp
 * static std::array<hal::byte, 128> receive_buffer{};
 *
 * // static storage
 * static hal::stm32f1::usart console(hal::stm32f1::peripheral::usart1,
 *                                    receive_buffer);
 *
 * // heap storage, owned as the interface
 * auto console = hal::make_owner<hal::stm32f1::usart>(
 *   allocator, hal::stm32f1::peripheral::usart1, receive_buffer);
 * ```
 */
export class usart final : public hal::serial
{
public:
  class interrupt;

  /**
   * @brief Claim a USART peripheral and set up its serial port
   *
   * Powers on and resets the USART, configures its TX/RX pins, and sets up
   * its receive DMA channel to continuously write incoming bytes into
   * `p_buffer` in a circular fashion.
   *
   * @param p_id - which USART peripheral to use. Must be `usart1`, `usart2`,
   * or `usart3`.
   * @param p_buffer - buffer that the receive DMA channel writes into. Must
   * outlive this object.
   * @param p_settings - serial settings to apply
   * @throws hal::operation_not_supported - if `p_id` is not `usart1`,
   * `usart2`, or `usart3`, if `p_buffer` is larger than the DMA controller
   * can address (`max_dma_length`), or if the baud rate can't be reached.
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * peripheral (see `claim()`), its TX or RX pin, or its receive DMA channel.
   * For example, a second `usart` for the same peripheral.
   */
  usart(peripheral p_id,
        std::span<hal::byte> p_buffer [[clang::lifetimebound]],
        hal::serial::settings const& p_settings = {});

  usart(usart const&) = delete;
  usart& operator=(usart const&) = delete;
  usart(usart&&) = delete;
  usart& operator=(usart&&) = delete;

  /// Stop the receive DMA channel, return the pins to their reset state, and
  /// power off the peripheral
  ~usart();

private:
  /// The pins, DMA request, and registers of one USART peripheral
  struct resources;

  /// @throws hal::operation_not_supported - if `p_id` is not `usart1`,
  /// `usart2`, or `usart3`.
  static resources const& resources_for(peripheral p_id);

  usart(peripheral p_id,
        resources const& p_resources,
        std::span<hal::byte> p_buffer,
        hal::serial::settings const& p_settings);

  void driver_configure(hal::serial::settings const& p_settings) override;
  void driver_write(mem::scatter_span<hal::byte const> p_data) override;
  hal::circular_span<hal::byte const> driver_receive_buffer() override;
  hal::usize driver_receive_count() override;

  peripheral m_id;
  pin m_tx;
  pin m_rx;
  dma_channel m_receive_dma;
  hal::stm32_generic::uart m_uart;
};

/**
 * @brief Runs a callback when a USART receives bytes
 *
 * Supports both events:
 *
 * - `idle`: the receive line has been quiet for one frame after a byte, which
 *   is about 87 µs at 115,200 baud.
 * - `high_water`: the receive buffer has filled to its middle or to its end.
 *
 * The callback always runs in the USART's own interrupt, so set that
 * interrupt's priority to choose the callback's. The bytes themselves are still
 * stored by DMA, without the CPU.
 *
 * A USART has one subscriber at a time, even with several `interrupt` objects.
 *
 * ```cpp
 * hal::stm32f1::usart port(hal::stm32f1::peripheral::usart1, receive_buffer);
 * hal::stm32f1::usart::interrupt port_interrupt(port);
 *
 * auto const subscription = port_interrupt.on_receive(
 *   my_callback, hal::serial_event::idle | hal::serial_event::high_water);
 * ```
 */
class usart::interrupt final : public hal::serial_interrupt
{
public:
  /// @param p_usart - the USART whose received bytes to report
  explicit interrupt(hal::ref<usart> p_usart [[clang::lifetimebound]]);
  interrupt(interrupt const&) = delete;
  interrupt& operator=(interrupt const&) = delete;
  interrupt(interrupt&&) = delete;
  interrupt& operator=(interrupt&&) = delete;
  ~interrupt() = default;

private:
  void driver_on_receive(hal::serial_receive_callback& p_callback,
                         hal::serial_event p_events) override;
  void driver_clear_receive() noexcept override;

  hal::ref<usart> m_usart;
};
}  // namespace hal::stm32f1::inline v2
