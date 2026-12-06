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

module hal.arm_mcu.stm32f1;

import std;

import hal;
import hal.util;
import hal.arm_mcu.stm32_generic;

import :constants;
import :pin;
import :power;
import :clock;
import :dma;

namespace hal::stm32f1 {
namespace {
/// TX/RX pin pair and receive DMA request for a supported USART peripheral
struct usart_resources
{
  pin tx;
  pin rx;
  dma_request receive_request;
};

/// @throws hal::operation_not_supported - if `p_id` is not `usart1`,
/// `usart2`, or `usart3`.
uptr peripheral_to_register(peripheral p_id)
{
  // See Chapter 3.3 "Memory" page 50 in RM0008 for these magic numbers
  switch (p_id) {
    case peripheral::usart1:
      return 0x4001'3800;
    case peripheral::usart2:
      return 0x4000'4400;
    case peripheral::usart3:
      return 0x4000'4800;
    default:
      throw hal::operation_not_supported(nullptr);
  }
}

/// @throws hal::operation_not_supported - if `p_id` is not `usart1`,
/// `usart2`, or `usart3`.
usart_resources resources_for(peripheral p_id)
{
  switch (p_id) {
    case peripheral::usart1:
      return { .tx = { .port = 'A', .pin = 9 },
               .rx = { .port = 'A', .pin = 10 },
               .receive_request = dma_request::usart1_rx };
    case peripheral::usart2:
      return { .tx = { .port = 'A', .pin = 2 },
               .rx = { .port = 'A', .pin = 3 },
               .receive_request = dma_request::usart2_rx };
    case peripheral::usart3:
      return { .tx = { .port = 'B', .pin = 10 },
               .rx = { .port = 'B', .pin = 11 },
               .receive_request = dma_request::usart3_rx };
    default:
      throw hal::operation_not_supported(nullptr);
  }
}

}  // namespace

usart::usart(peripheral p_id,
             std::span<hal::byte> p_buffer,
             hal::serial::settings const& p_settings)
  : m_id(p_id)
  , m_tx(resources_for(p_id).tx)
  , m_rx(resources_for(p_id).rx)
  // Claims the channel first, so its destructor releases it if anything
  // below throws.
  , m_receive_dma(resources_for(p_id).receive_request)
  , m_uart(
      // NOLINTNEXTLINE(performance-no-int-to-ptr)
      reinterpret_cast<void*>(peripheral_to_register(p_id)),
      p_buffer)
{
  if (p_buffer.size() > max_dma_length) {
    throw hal::operation_not_supported(this);
  }
  // Throws if the baud rate can't be reached, before anything is claimed. The
  // configure() call below then can't throw, so nothing needs undoing.
  [[maybe_unused]] auto const brr =
    stm32_generic::compute_usart_brr(frequency(m_id), p_settings.baud_rate);
  // Claim everything or nothing: check first, so a claim that succeeds is
  // never left behind by one that throws.
  if (is_claimed(m_id) or is_pin_claimed(m_tx) or is_pin_claimed(m_rx)) {
    throw hal::device_or_resource_busy(this);
  }
  claim(m_id);
  power_on(m_id);
  // Start from the reset state, whatever ran before (e.g. a bootloader) left.
  reset_peripheral(m_id);

  m_uart.configure(p_settings, frequency(m_id));

  claim_pin(m_tx);
  claim_pin(m_rx);
  m_receive_dma.receive_circular(*m_uart.data_register(), p_buffer);
  configure_pin(m_tx, push_pull_alternative_output);
  configure_pin(m_rx, input_pull_up);
}

usart::~usart()
{
  // Stop DMA writing into the receive buffer, which may be freed next.
  m_receive_dma.stop();
  reset_pin(m_tx);
  reset_pin(m_rx);
  release_pin(m_tx);
  release_pin(m_rx);
  power_off(m_id);
  release(m_id);
}

void usart::driver_configure(hal::serial::settings const& p_settings)
{
  m_uart.configure(p_settings, frequency(m_id));
}

void usart::driver_write(mem::scatter_span<hal::byte const> p_data)
{
  m_uart.write(p_data);
}

hal::circular_span<hal::byte const> usart::driver_receive_buffer()
{
  return m_uart.receive_buffer();
}

hal::usize usart::driver_receive_count()
{
  return m_receive_dma.circular_received();
}
}  // namespace hal::stm32f1
