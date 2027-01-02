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

export module hal.arm_mcu.stm32_generic:uart;

import std;

import hal;
import hal.util;
import hal.arm_mcu.cortex_m;

namespace hal::stm32_generic::inline v2 {
/// @cond INTERNAL
/// Namespace for the status registers (SR) bit masks
namespace status_reg {
/// Indicates if the transmit data register is empty and can be loaded with
/// another byte.
constexpr auto transit_empty = hal::bit_mask::from<7>();

/// Indicates that a received byte is waiting in the data register
constexpr auto receive_not_empty = hal::bit_mask::from<5>();

/// Indicates that the receive line has been idle for one frame since the last
/// byte. Cleared by reading the status register, then the data register.
constexpr auto idle = hal::bit_mask::from<4>();
}  // namespace status_reg

/// Namespace for the control registers (CR1, CR3) bit masks and predefined
/// settings constants.
namespace control_reg {
/// When this bit is cleared the USART prescalers and outputs are stopped
/// and the end of the current byte transfer in order to reduce power
/// consumption. (CR1)
constexpr auto usart_enable = hal::bit_mask::from<13>();

/// Enables DMA receiver (CR3)
constexpr auto dma_receiver_enable = hal::bit_mask::from<6>();

/// Raise the USART's interrupt while the idle status is set (CR1)
constexpr auto idle_interrupt_enable = hal::bit_mask::from<4>();

/// This bit enables the transmitter. (CR1)
constexpr auto transmitter_enable = hal::bit_mask::from<3>();

/// This bit enables the receiver. (CR1)
constexpr auto receive_enable = hal::bit_mask::from<2>();

/// Enable USART + Enable Receive + Enable Transmitter
constexpr auto control_settings1 = hal::bit_value(0UL)
                                     .set<control_reg::usart_enable>()
                                     .set<control_reg::receive_enable>()
                                     .set<control_reg::transmitter_enable>()
                                     .to<std::uint16_t>();

/// Make sure that DMA is enabled for receive only
constexpr auto control_settings3 = hal::bit_value(0UL)
                                     .set<control_reg::dma_receiver_enable>()
                                     .to<std::uint16_t>();
}  // namespace control_reg

/// @endcond

/**
 * @brief Compute the baud rate register (BRR) value for a baud rate
 *
 * With 16x oversampling, BRR holds USARTDIV = f_ck / (16 * baud) as a fixed
 * point number with 4 fractional bits, so BRR = f_ck / baud. It is rounded to
 * the nearest value, which keeps the baud rate error within half a step.
 *
 * @param p_frequency - frequency of the input clock to the peripheral
 * @param p_baud_rate - the baud rate to run at
 * @return u16 - the value to write to BRR
 * @throws hal::operation_not_supported - if the baud rate is zero, faster
 * than `p_frequency / 16` (USARTDIV must be at least 1), or slower than BRR
 * can divide down to.
 */
export [[nodiscard]] u16 compute_usart_brr(hertz p_frequency, hertz p_baud_rate)
{
  u32 const frequency = p_frequency.numerical_value_in(hal::hertz::unit);
  u32 const baud_rate = p_baud_rate.numerical_value_in(hal::hertz::unit);
  if (baud_rate == 0) {
    throw hal::operation_not_supported(nullptr);
  }

  constexpr u32 smallest_brr = 1U << 4U;  // USARTDIV of 1.0
  constexpr u32 largest_brr = 0xFFFF;
  // frequency / baud_rate, rounded to the nearest, half up. Rounds by the
  // remainder rather than adding half the baud rate first, which could
  // overflow 32 bits.
  auto const quotient = frequency / baud_rate;
  auto const remainder = frequency % baud_rate;
  auto const round_up = (remainder >= (baud_rate - (baud_rate / 2U))) ? 1U : 0U;
  auto const brr = quotient + round_up;
  if (brr < smallest_brr || brr > largest_brr) {
    throw hal::operation_not_supported(nullptr);
  }
  return static_cast<u16>(brr);
}

/// @cond INTERNAL
struct usart_t
{
  std::uint32_t volatile status;
  std::uint32_t volatile data;
  std::uint32_t volatile baud_rate;
  std::uint32_t volatile control1;
  std::uint32_t volatile control2;
  std::uint32_t volatile control3;
  std::uint32_t volatile guard_time_and_prescale;
};

/// @endcond

/**
 * @brief A generic uart implementation for all stm32 series MCUs
 *
 * This class is meant to only be used by platform libraries or drivers
 * aiming to be platform libraries for stm32 devices. Application developers
 * should use the driver specific to their platform instead of this class as
 * they handle proper initialization for you.
 *
 * This driver is synchronous/blocking for writes. It does not participate
 * in the async::context/coroutine model.
 *
 * This driver does not count received bytes itself. The receive buffer is
 * exposed via `receive_buffer()`; the platform specific driver is
 * responsible for counting the bytes DMA writes and reporting them as the
 * `hal::serial::receive_count()` value, since DMA control is external to the
 * USART peripheral itself.
 */
export class uart
{
public:
  /**
   * @brief Construct a new uart object
   *
   * Care must be taken when constructing this object. The constructor does
   * not and cannot power on the uart peripheral. Accessing the peripheral's
   * registers without it be powered on (or provided a clock), will result
   * in a memory fault as the peripheral cannot ACK the CPU when it attempts
   * to access the peripheral's registers. The power management system for
   * each peripheral across the stm32 series of MCUs is different, meaning
   * its not something that can efficiently be manged by this generic
   * driver.
   *
   * @param p_uart - uart peripheral address
   * @param p_receive_buffer - buffer that the uart's receive DMA channel is
   * configured to write into
   */
  uart(void* p_uart, std::span<hal::byte> p_receive_buffer)
    : m_uart(p_uart)
    , m_receive_buffer(p_receive_buffer)
  {
  }

  /**
   * @brief Configures the serial port based on the settings
   *
   * @param p_settings - serial settings
   * @param p_frequency - frequency of the input clock to the peripheral
   * @throws hal::operation_not_supported - if the baud rate can't be reached
   * from `p_frequency` (see `compute_usart_brr()`). The peripheral is left
   * as it was.
   *
   * The idle interrupt stays enabled or disabled, as it was.
   */
  void configure(hal::serial::settings const& p_settings,
                 hal::hertz p_frequency)
  {
    // Computed first, so a baud rate that can't be reached changes nothing.
    auto const brr = compute_usart_brr(p_frequency, p_settings.baud_rate);

    auto& uart_reg = reg();
    bool const idle_interrupt_enabled = idle_interrupt();
    uart_reg.control1 =
      hal::bit_value<u32>(control_reg::control_settings1)
        .insert<control_reg::idle_interrupt_enable>(idle_interrupt_enabled)
        .get();

    // NOTE: We leave control settings 2 alone as it is for features beyond
    //       basic UART such as USART clock, USART port network (LIN), and
    //       other things.

    uart_reg.control3 = control_reg::control_settings3;
    uart_reg.baud_rate = brr;
    configure_format(p_settings);
  }

  /**
   * @brief STM32 Common write function
   *
   * This call blocks until every byte has been written.
   *
   * @param p_data - data to be written to the uart's transmit line
   */
  void write(mem::scatter_span<hal::byte const> p_data)
  {
    auto& uart_reg = reg();

    for (auto const byte : p_data) {
      while (not bit_is_set<status_reg::transit_empty>(uart_reg.status)) {
        continue;
      }
      // Load the next byte into the data register
      uart_reg.data = byte;
    }
  }

  /**
   * @brief Returns this driver's receive buffer
   *
   * The receive DMA channel is configured (by the platform specific driver)
   * to write incoming bytes into this buffer in a circular fashion. Use
   * this along with the DMA controller's position (converted by the
   * platform specific driver into a `hal::serial` receive cursor) to
   * determine what new data has arrived.
   *
   * @return hal::circular_span<hal::byte const> - view over the receive
   * buffer supplied at construction.
   */
  [[nodiscard]] hal::circular_span<hal::byte const> receive_buffer() const
  {
    return m_receive_buffer;
  }

  /**
   * @return u32 volatile* - address of the uart's data register. Used by
   * the platform specific driver to configure the receive DMA channel.
   */
  [[nodiscard]] u32 volatile* data_register()
  {
    return &reg().data;
  }

  /**
   * @brief Turn the idle interrupt on or off
   *
   * While it's on, the USART raises its interrupt each time the receive line
   * goes idle, which is once it has been quiet for one frame after a byte.
   * Turning it on forgets an idle line from before.
   *
   * The USART's interrupt handler must call `handle_idle_interrupt()`.
   *
   * @param p_enable - true turns the interrupt on
   */
  void idle_interrupt(bool p_enable)
  {
    if (p_enable) {
      std::ignore = clear_idle();
    }
    bit_modify(reg().control1)
      .insert<control_reg::idle_interrupt_enable>(p_enable);
  }

  /**
   * @brief Whether the idle interrupt is on
   *
   * @return true - the USART raises its interrupt when the receive line goes
   * idle
   */
  [[nodiscard]] bool idle_interrupt()
  {
    return bit_is_set<control_reg::idle_interrupt_enable>(reg().control1);
  }

  /**
   * @brief Handle the idle interrupt, from the USART's interrupt handler
   *
   * Call it each time the handler runs, for any reason. It finds out whether
   * the line went idle, and lets the USART report the next time. Nothing else
   * needs to call it.
   *
   * ```cpp
   * void usart1_handler()
   * {
   *   if (usart1.handle_idle_interrupt()) {
   *     // The receive line went idle
   *   }
   * }
   * ```
   *
   * @return true - the line went idle since the last call
   * @return false - the line didn't go idle, or the idle interrupt is off
   */
  [[nodiscard]] bool handle_idle_interrupt()
  {
    return idle_interrupt() and clear_idle();
  }

private:
  /// Clear the idle status, and return whether it was set
  [[nodiscard]] bool clear_idle()
  {
    auto& uart_reg = reg();
    // Reading the status register and then the data register clears the idle
    // status, but the DMA reads the data register too. If a byte arrives in
    // between, reading it here could take it away from the DMA. So keep that
    // gap to a few cycles, by not letting another interrupt run in it.
    hal::cortex_m::interrupt_mask_guard const masked;
    auto const status = uart_reg.status;
    if (not bit_is_set<status_reg::idle>(status)) {
      return false;
    }
    // If a byte is waiting, the DMA is about to read it, and that clears the
    // idle status as well.
    if (not bit_is_set<status_reg::receive_not_empty>(status)) {
      // Not std::ignore, which takes a reference and never reads the register
      [[maybe_unused]] u32 const data = uart_reg.data;
    }
    return true;
  }

  void configure_format(hal::serial::settings const& p_settings)
  {
    constexpr auto parity_selection = bit_mask::from<9>();
    constexpr auto parity_control = bit_mask::from<10>();
    constexpr auto word_length = bit_mask::from<12>();
    constexpr auto stop = bit_mask::from<12, 13>();

    bool const parity_enable =
      (p_settings.parity != hal::serial::settings::parity::none);
    bool const parity =
      (p_settings.parity == hal::serial::settings::parity::odd);
    bool const double_stop =
      (p_settings.stop == hal::serial::settings::stop_bits::two);
    std::uint16_t const stop_value = (double_stop) ? 0b10U : 0b00U;

    // Parity codes are: 0 for Even and 1 for Odd, thus the expression above
    // sets the bool to TRUE when odd and zero when something else. This
    // value is ignored if the parity is NONE since parity_enable will be
    // zero.
    auto& uart_reg = reg();
    bit_modify(uart_reg.control1)
      .insert<parity_control>(parity_enable)
      .insert<parity_selection>(parity)
      .insert<word_length>(0U);

    bit_modify(uart_reg.control2).insert<stop>(stop_value);
  }

  [[nodiscard]] usart_t& reg()
  {
    return *reinterpret_cast<usart_t*>(m_uart);
  }

  void* m_uart;
  std::span<hal::byte> m_receive_buffer;
};
}  // namespace hal::stm32_generic::inline v2
