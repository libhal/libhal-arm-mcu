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
import hal.arm_mcu.cortex_m;
import hal.arm_mcu.stm32_generic;

import :constants;
import :pin;
import :power;
import :clock;
import :dma;

namespace hal::stm32f1::inline v2 {
struct usart::resources
{
  pin tx;
  pin rx;
  dma_request receive_request;
  uptr registers;
};

usart::resources const& usart::resources_for(peripheral p_id)
{
  // See Chapter 3.3 "Memory" page 50 in RM0008 for the register addresses
  static constexpr resources usart1{
    .tx = { .port = 'A', .pin = 9 },
    .rx = { .port = 'A', .pin = 10 },
    .receive_request = dma_request::usart1_rx,
    .registers = 0x4001'3800,
  };
  static constexpr resources usart2{
    .tx = { .port = 'A', .pin = 2 },
    .rx = { .port = 'A', .pin = 3 },
    .receive_request = dma_request::usart2_rx,
    .registers = 0x4000'4400,
  };
  static constexpr resources usart3{
    .tx = { .port = 'B', .pin = 10 },
    .rx = { .port = 'B', .pin = 11 },
    .receive_request = dma_request::usart3_rx,
    .registers = 0x4000'4800,
  };
  switch (p_id) {
    case peripheral::usart1:
      return usart1;
    case peripheral::usart2:
      return usart2;
    case peripheral::usart3:
      return usart3;
    default:
      throw hal::operation_not_supported(nullptr);
  }
}

usart::usart(peripheral p_id,
             std::span<hal::byte> p_buffer,
             hal::serial::settings const& p_settings)
  : usart(p_id, resources_for(p_id), p_buffer, p_settings)
{
}

usart::usart(peripheral p_id,
             resources const& p_resources,
             std::span<hal::byte> p_buffer,
             hal::serial::settings const& p_settings)
  : m_id(p_id)
  , m_tx(p_resources.tx)
  , m_rx(p_resources.rx)
  // Claims the channel first, so its destructor releases it if anything
  // below throws.
  , m_receive_dma(p_resources.receive_request)
  , m_uart(
      // NOLINTNEXTLINE(performance-no-int-to-ptr)
      reinterpret_cast<void*>(p_resources.registers),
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

// ---- interrupt -------------------------------------------------------------

namespace {
/// Who to call when a USART receives bytes, and why
struct receive_subscriber
{
  hal::serial_receive_callback* volatile callback = nullptr;
  hal::stm32_generic::uart* uart = nullptr;
  /// Whether the subscriber asked for `idle`. `high_water` needs no flag: the
  /// DMA only reports half filled buffers if the subscriber asked for them.
  bool reports_idle = false;
  /// Set when the DMA has filled another half of the receive buffer
  std::atomic<bool> half_filled = false;
};

/// One for each of usart1, usart2 and usart3
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
constinit std::array<receive_subscriber, 3> subscribers{};

[[gnu::noinline]] void report_receive_events(receive_subscriber& p_subscriber)
{
  auto* const callback = p_subscriber.callback;
  if (callback == nullptr) {
    return;
  }
  bool const idle =
    p_subscriber.reports_idle and p_subscriber.uart->take_idle();
  bool const high_water =
    p_subscriber.half_filled.exchange(false, std::memory_order_relaxed);
  if (idle and high_water) {
    callback->callback(hal::serial_event::idle | hal::serial_event::high_water);
  } else if (idle) {
    callback->callback(hal::serial_event::idle);
  } else if (high_water) {
    callback->callback(hal::serial_event::high_water);
  }
}

template<std::size_t Index>
void usart_isr()
{
  report_receive_events(subscribers[Index]);
}

// Only passes the event on to the USART's interrupt. If this ran the callback
// itself, it could interrupt the callback when the application gives the two
// interrupts different priorities.
template<std::size_t Index, dma_request Request, irq Interrupt>
void receive_dma_isr()
{
  dma_channel::handle_interrupt(Request);
  subscribers[Index].half_filled.store(true, std::memory_order_relaxed);
  cortex_m::pend_interrupt(Interrupt);
}

struct receive_interrupts
{
  receive_subscriber* subscriber;
  irq interrupt;
  cortex_m::interrupt_pointer usart_handler;
  cortex_m::interrupt_pointer dma_handler;
};

[[nodiscard]] receive_interrupts interrupts_for(peripheral p_id)
{
  switch (p_id) {
    case peripheral::usart1:
      return { .subscriber = &subscribers[0],
               .interrupt = irq::usart1,
               .usart_handler = usart_isr<0>,
               .dma_handler =
                 receive_dma_isr<0, dma_request::usart1_rx, irq::usart1> };
    case peripheral::usart2:
      return { .subscriber = &subscribers[1],
               .interrupt = irq::usart2,
               .usart_handler = usart_isr<1>,
               .dma_handler =
                 receive_dma_isr<1, dma_request::usart2_rx, irq::usart2> };
    default:
      // The usart's constructor rejects everything but the three USARTs
      return { .subscriber = &subscribers[2],
               .interrupt = irq::usart3,
               .usart_handler = usart_isr<2>,
               .dma_handler =
                 receive_dma_isr<2, dma_request::usart3_rx, irq::usart3> };
  }
}
}  // namespace

usart::interrupt::interrupt(hal::ref<usart> p_usart)
  : m_usart(p_usart)
{
}

void usart::interrupt::driver_on_receive(
  hal::serial_receive_callback& p_callback,
  hal::serial_event p_events)
{
  auto const interrupts = interrupts_for(m_usart->m_id);
  auto& subscriber = *interrupts.subscriber;
  if (subscriber.callback != nullptr) {
    throw hal::subscription_busy(this);
  }
  constexpr auto supported =
    hal::serial_event::idle | hal::serial_event::high_water;
  if ((p_events | supported) != supported) {
    throw hal::operation_not_supported(this);
  }

  subscriber.uart = &m_usart->m_uart;
  subscriber.reports_idle = p_events & hal::serial_event::idle;
  subscriber.half_filled.store(false, std::memory_order_relaxed);
  // Everything else is in place before the interrupt can see the callback
  std::atomic_signal_fence(std::memory_order_seq_cst);
  subscriber.callback = &p_callback;

  cortex_m::enable_interrupt(interrupts.interrupt, interrupts.usart_handler);
  if (p_events & hal::serial_event::high_water) {
    m_usart->m_receive_dma.interrupt_each_half(interrupts.dma_handler);
  }
  if (subscriber.reports_idle) {
    m_usart->m_uart.enable_idle_interrupt();
  }
}

void usart::interrupt::driver_clear_receive() noexcept
{
  auto const interrupts = interrupts_for(m_usart->m_id);
  m_usart->m_uart.disable_idle_interrupt();
  m_usart->m_receive_dma.interrupt_each_lap();
  cortex_m::disable_interrupt(interrupts.interrupt);
  interrupts.subscriber->callback = nullptr;
}
}  // namespace hal::stm32f1::inline v2
