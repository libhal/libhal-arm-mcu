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

module arm_mcu_demos;

import std;

import hal;
import hal.arm_mcu.stm32f1;
import hal.arm_mcu.cortex_m;

namespace {
/// Copies memory with a DMA1 channel, claimed for as long as it lives
class dma_copier final : public memory_copier
{
public:
  dma_copier()
    : m_channel(hal::stm32f1::dma_channel::try_claim_any())
  {
    if (not m_channel) {
      throw hal::device_or_resource_busy(this);
    }
  }

private:
  void driver_copy(std::span<hal::byte const> p_source,
                   std::span<hal::byte> p_destination) override
  {
    // One DMA transfer moves at most 65,535 bytes or words. A multiple of 4
    // keeps every chunk word aligned.
    constexpr std::size_t chunk = 65'532;
    auto const length = std::min(p_source.size(), p_destination.size());

    hal::notifier::scope operation(m_notifier,
                                   [this]() noexcept { m_channel->stop(); });
    for (std::size_t offset = 0; offset < length; offset += chunk) {
      auto const count = std::min(chunk, length - offset);
      m_channel->copy(p_source.subspan(offset, count),
                      p_destination.subspan(offset, count),
                      m_notifier);
      while (m_channel->remaining() != 0) {
        if (m_channel->failed()) {
          throw hal::io_error(this);
        }
        operation.wait();
      }
    }
  }

  std::optional<hal::stm32f1::dma_channel> m_channel;
  hal::notifier m_notifier;
};
}  // namespace

namespace resources {
hal::static_ref<memory_copier> copier()
{
  static dma_copier copier;
  return copier;
}

hal::static_ref<hal::steady_clock> clock()
{
  static hal::cortex_m::dwt_counter counter(
    hal::stm32f1::frequency(hal::stm32f1::peripheral::cpu));
  return counter;
}

hal::static_ref<hal::timed_interrupt> timer()
{
  static hal::stm32f1::timer timer2(hal::stm32f1::peripheral::timer2);
  return timer2;
}

hal::static_ref<hal::steady_clock> timer_clock()
{
  static hal::stm32f1::timer_clock_16bit timer3(
    hal::stm32f1::peripheral::timer3);
  return timer3;
}

hal::static_ref<hal::steady_clock> wide_timer_clock()
{
  static hal::stm32f1::chained_32bit_timer_clock tim1_tim4(
    hal::stm32f1::timer_pair::timer1_timer4);
  return tim1_tim4;
}

/// TIM3 with only PB1 (CH4): MicroMod A1, pin 38
using timer3_pwm = hal::stm32f1::pwm<hal::stm32f1::timer3::pb1>;

hal::static_ref<timer3_pwm> timer3()
{
  static timer3_pwm pwm3;
  return pwm3;
}

hal::static_ref<hal::pwm16> pwm()
{
  return timer3();
}

hal::pwm16_channel pwm_channel()
{
  return timer3()->channel<hal::stm32f1::timer3::pb1>();
}

hal::static_ref<hal::rotation_sensor> quadrature_encoder()
{
  // TIM3: A on PA6 (MicroMod CIPO, pin 64), B on PA7 (COPI, pin 62). 100
  // pulses per turn is a guess: set the encoder's own.
  static hal::stm32f1::timer3_pa6_pa7_encoder encoder(100);
  return encoder;
}

hal::static_ref<hal::output_pin> status_led()
{
  static hal::stm32f1::output_pin led({ .port = 'C', .pin = 13 });
  return led;
}

hal::static_ref<hal::input_pin> input_pin()
{
  static hal::stm32f1::input_pin pin({ .port = 'B', .pin = 4 });
  return pin;
}

/// The same pin as input_pin(): a button that connects it to ground, so a
/// press is a falling edge and a release a rising one. No demo uses both.
hal::static_ref<hal::edge_triggered_interrupt> edge_interrupt()
{
  static hal::stm32f1::edge_triggered_interrupt button(
    { .port = 'B', .pin = 4 },
    hal::pin_resistor::pull_up,
    { .trigger = hal::edge_trigger::both });
  return button;
}

namespace {
hal::static_ref<hal::stm32f1::can> can_device()
{
  static hal::no_op_lock single_context;
  // PB8/PB9: the CAN pins on the MicroMod connector. The default, PA11/PA12,
  // are also the USB pins.
  static hal::stm32f1::can can1(single_context,
                                { .pins = hal::stm32f1::can_pins::pb9_pb8 });
  return can1;
}
}  // namespace

hal::static_ref<hal::can_bus_manager> can_bus_manager()
{
  static hal::stm32f1::can::bus_manager bus_manager(can_device());
  return bus_manager;
}

hal::static_ref<hal::can_transceiver> can_transceiver()
{
  static std::array<hal::can_message, 16> receive_buffer{};
  static hal::stm32f1::can::transceiver transceiver(can_device(),
                                                    receive_buffer);
  return transceiver;
}

hal::static_ref<hal::can_interrupt> can_interrupt()
{
  static hal::stm32f1::can::interrupt interrupt(can_device());
  return interrupt;
}

hal::static_ref<hal::can_id_filter> can_identifier_filter()
{
  static hal::stm32f1::can::identifier_filters filters(can_device());
  return filters[0];
}

namespace {
/// USB uses PA11/PA12 (the MicroMod USB lines) and the packet memory it
/// shares with CAN1, so a demo can use USB or CAN, not both.
hal::static_ref<hal::stm32f1::usb> usb_device()
{
  static hal::stm32f1::usb usb1;
  return usb1;
}

hal::static_ref<hal::stm32f1::usb::bulk_endpoints> usb_bulk_endpoints()
{
  static hal::stm32f1::usb::bulk_endpoints endpoints(usb_device());
  return endpoints;
}

hal::static_ref<hal::stm32f1::usb::interrupt_endpoints>
usb_interrupt_endpoints()
{
  static hal::stm32f1::usb::interrupt_endpoints endpoints(usb_device());
  return endpoints;
}
}  // namespace

hal::static_ref<hal::usb::control_endpoint> usb_control_endpoint()
{
  return usb_device();
}

hal::static_ref<hal::usb::bulk_in_endpoint> usb_bulk_in_endpoint()
{
  return usb_bulk_endpoints().member(&hal::stm32f1::usb::bulk_endpoints::in);
}

hal::static_ref<hal::usb::bulk_out_endpoint> usb_bulk_out_endpoint()
{
  return usb_bulk_endpoints().member(&hal::stm32f1::usb::bulk_endpoints::out);
}

hal::static_ref<hal::usb::interrupt_in_endpoint> usb_interrupt_in_endpoint()
{
  return usb_interrupt_endpoints().member(
    &hal::stm32f1::usb::interrupt_endpoints::in);
}

hal::static_ref<hal::usb::interrupt_out_endpoint> usb_interrupt_out_endpoint()
{
  return usb_interrupt_endpoints().member(
    &hal::stm32f1::usb::interrupt_endpoints::out);
}

namespace {
hal::static_ref<hal::stm32f1::usart> console_usart()
{
  static std::array<hal::byte, 128> receive_buffer{};
  static hal::stm32f1::usart usart1(hal::stm32f1::peripheral::usart1,
                                    receive_buffer);
  return usart1;
}
}  // namespace

hal::static_ref<hal::serial> console()
{
  return console_usart();
}

hal::static_ref<hal::serial_interrupt> console_interrupt()
{
  static hal::stm32f1::usart::interrupt interrupt(console_usart());
  return interrupt;
}

hal::static_ref<hal::stm32f1::adc> adc1()
{
  static hal::no_op_lock single_context;
  static hal::stm32f1::adc manager(
    hal::stm32f1::peripheral::adc1, *clock(), single_context);
  return manager;
}

hal::static_ref<hal::adc16> adc()
{
  static hal::stm32f1::adc::channel channel(*adc1(),
                                            hal::stm32f1::adc_pins::pb0);
  return channel;
}

hal::static_ref<hal::stream_adc16> stream_adc()
{
  using namespace mp_units::si::unit_symbols;
  static hal::stm32f1::adc::stream stream(
    *adc1(), hal::stm32f1::adc_pins::pb0, 10 * kHz);
  return stream;
}

hal::static_ref<hal::i2c> i2c()
{
  static hal::stm32f1::polled_i2c i2c1(hal::stm32f1::peripheral::i2c1, clock());
  return i2c1;
}

hal::static_ref<hal::spi_channel> spi_channel()
{
  using namespace mp_units::si::unit_symbols;
  static hal::no_op_lock single_context;
  static hal::spi_bus_manager spi1(
    [] { return hal::stm32f1::dma_spi(hal::stm32f1::peripheral::spi1); },
    single_context);
  static hal::stm32f1::output_pin chip_select({ .port = 'A', .pin = 4 });
  static hal::spi_bus_channel channel(
    spi1, chip_select, { .clock_rate = 1 * MHz });
  return channel;
}
}  // namespace resources

void initialize_platform()
{
  hal::cortex_m::initialize_interrupts<hal::stm32f1::irq::max>();

  // Set the MCU to its maximum clock speed: the 8 MHz crystal times 9 gives
  // 72 MHz. The USB peripheral needs exactly 48 MHz, which is 72 MHz / 1.5.
  hal::stm32f1::configure_clocks(hal::stm32f1::clock_tree{
    .high_speed_external = 8 * mp_units::si::unit_symbols::MHz,
    .pll = {
      .enable = true,
      .source = hal::stm32f1::pll_source::high_speed_external,
      .multiply = hal::stm32f1::pll_multiply::multiply_by_9,
      .usb = {
        .divider = hal::stm32f1::usb_divider::divide_by_1_point_5,
      }
    },
    .system_clock = hal::stm32f1::system_clock_select::pll,
    .ahb = {
      .divider = hal::stm32f1::ahb_divider::divide_by_1,
      .apb1 = {
        .divider = hal::stm32f1::apb_divider::divide_by_2,
      },
      .apb2 = {
        .divider = hal::stm32f1::apb_divider::divide_by_1,
        .adc = {
          .divider = hal::stm32f1::adc_divider::divide_by_6,
        }
      },
    },
  });

  hal::stm32f1::activate_mco_pa8(
    hal::stm32f1::mco_source::pll_clock_divided_by_2);

  hal::stm32f1::release_jtag_pins();

  // Blocking calls such as hal::sleep_for() sleep the CPU with WFI, woken by
  // SysTick. Constructed after the clocks are configured, since SysTick counts
  // CPU cycles. The waiter installs itself when constructed. It has a clock of
  // its own, because an interrupt must not read the same one.
  static hal::cortex_m::systick_timer timer(
    hal::stm32f1::frequency(hal::stm32f1::peripheral::cpu));
  static hal::cortex_m::dwt_counter wait_clock(
    hal::stm32f1::frequency(hal::stm32f1::peripheral::cpu));
  static hal::cortex_m::wfi_waiter waiter(timer, wait_clock);

  // std::printf(), std::getchar() and the rest of stdio use the console. It's
  // constructed after the clocks, since its baud rate depends on them.
  hal::cortex_m::connect_stdio(resources::console());
}
