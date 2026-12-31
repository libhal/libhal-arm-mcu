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

// Runs the generic SPI driver on the host. achievable_clock_rate() is pure
// arithmetic. The transfers get ordinary memory as the peripheral's registers.

#include <boost/ut.hpp>

import std;

import hal;
import hal.arm_mcu;

namespace {
// Boost.UT can't print quantities, so tests compare plain hertz values.
auto hz(hal::hertz p_rate)
{
  return p_rate.numerical_value_in(hal::hertz::unit);
}

void spi_test()
{
  using namespace boost::ut;
  using namespace mp_units::si::unit_symbols;
  using hal::stm32_generic::achievable_clock_rate;

  "picks the fastest prescaler that doesn't exceed the request"_test = []() {
    // Setup
    auto const peripheral_clock = 8 * MHz;

    // Exercise + Verify
    expect(that % hz(2 * MHz) ==
           hz(achievable_clock_rate(peripheral_clock, 2 * MHz)));
    expect(that % hz(500 * kHz) ==
           hz(achievable_clock_rate(peripheral_clock, 500 * kHz)));
  };

  "never runs faster than the request"_test = []() {
    // Setup
    auto const peripheral_clock = 8 * MHz;

    // Exercise
    // 8 MHz / 3 MHz rounds down to 2, which would give 4 MHz.
    auto const rate = achievable_clock_rate(peripheral_clock, 3 * MHz);

    // Verify
    expect(that % hz(2 * MHz) == hz(rate));
  };

  "a request above the maximum gets the maximum"_test = []() {
    // Setup
    auto const peripheral_clock = 72 * MHz;

    // Exercise
    auto const rate = achievable_clock_rate(peripheral_clock, 100 * MHz);

    // Verify
    expect(that % hz(36 * MHz) == hz(rate));
  };

  "the slowest prescaler is 256"_test = []() {
    // Setup
    auto const peripheral_clock = 8 * MHz;

    // Exercise
    auto const rate = achievable_clock_rate(peripheral_clock, 31'250 * Hz);

    // Verify
    expect(that % hz(31'250 * Hz) == hz(rate));
  };

  "a request below the minimum gets the slowest rate"_test = []() {
    // Setup
    auto const peripheral_clock = 72 * MHz;

    // Exercise + Verify
    // 72 MHz / 256 = 281.25 kHz is the slowest the bus can go.
    expect(that % hz(281'250 * Hz) ==
           hz(achievable_clock_rate(peripheral_clock, 1 * kHz)));
    // 72 MHz / 1.098 kHz = 65,573. Truncated to 16 bits that was 37, which
    // the old range check passed, running the bus at 1.125 MHz.
    expect(that % hz(281'250 * Hz) ==
           hz(achievable_clock_rate(peripheral_clock, 1'098 * Hz)));
  };

  "a zero clock rate gets the slowest rate"_test = []() {
    // Exercise + Verify
    expect(that % hz(31'250 * Hz) ==
           hz(achievable_clock_rate(8 * MHz, 0 * Hz)));
  };
}

/// Memory in place of the SPI registers. The status says that the peripheral
/// is always ready and never busy. The data register keeps what's written to
/// it, so each byte sent is also the byte received, as if COPI and CIPO were
/// connected.
struct fake_registers
{
  static constexpr hal::u32 ready = 0b11;
  static constexpr hal::u32 dma_enables = 0b11;

  std::array<hal::u32, 9> words{};

  fake_registers()
  {
    words[2] = ready;
  }

  [[nodiscard]] hal::u32 control_register2() const
  {
    return words[1];
  }
};

/// A DMA channel that finishes each transfer at once, and records them
struct fake_dma
{
  std::vector<std::string> transfers;
  int stops = 0;
  /// When true, transfers fail instead of finishing
  bool fails = false;

  void receive(hal::u32 volatile&,
               std::span<hal::byte> p_buffer,
               hal::notifier&)
  {
    std::ranges::fill(p_buffer, hal::byte{ 0xAA });
    transfers.push_back(std::format("receive {}", p_buffer.size()));
  }

  void receive_discarding(hal::u32 volatile&,
                          hal::byte&,
                          std::size_t p_count,
                          hal::notifier&)
  {
    transfers.push_back(std::format("discard {}", p_count));
  }

  void transmit(hal::u32 volatile&,
                std::span<hal::byte const> p_data,
                hal::notifier&)
  {
    transfers.push_back(std::format("transmit {}", p_data.size()));
  }

  void transmit_repeated(hal::u32 volatile&,
                         hal::byte const& p_value,
                         std::size_t p_count,
                         hal::notifier&)
  {
    transfers.push_back(std::format("repeat {:02X} {}", p_value, p_count));
  }

  void stop()
  {
    stops++;
  }

  [[nodiscard]] std::size_t remaining() const
  {
    return fails ? 1 : 0;
  }

  [[nodiscard]] bool failed() const
  {
    return fails;
  }
};

/// A waiter for transfers that never have to wait
class idle_waiter final : public hal::waiter
{
private:
  void driver_notify() noexcept override
  {
  }

  void driver_wait() override
  {
  }

  time_point driver_now() override
  {
    return time_point{};
  }

  bool driver_wait_until(time_point) override
  {
    return false;
  }

  void driver_sleep_for(hal::time_duration) override
  {
  }

  void driver_clear() noexcept override
  {
  }
};

hal::waiter& provide_waiter()
{
  static idle_waiter waiter;
  return waiter;
}

using strings = std::vector<std::string>;

void transfer_test()
{
  using namespace boost::ut;

  "a polled transfer sends, receives and adds filler bytes"_test = []() {
    // Setup
    fake_registers registers;
    hal::stm32_generic::spi driver(registers.words.data());
    std::array<hal::byte, 2> const sent{ 0x12, 0x34 };
    std::array<hal::byte, 4> received{};

    // Exercise
    driver.transfer(sent, received, 0xF0);

    // Verify
    expect(received == std::array<hal::byte, 4>{ 0x12, 0x34, 0xF0, 0xF0 });
  };

  "a DMA transfer uses both channels for each run"_test = []() {
    // Setup
    fake_registers registers;
    hal::stm32_generic::spi driver(registers.words.data());
    fake_dma transmit;
    fake_dma receive;
    std::array<hal::byte, 2> const sent{ 0x12, 0x34 };
    std::array<hal::byte, 5> received{};

    // Exercise: 2 bytes both ways, then 3 bytes in with filler out
    driver.transfer(sent, received, 0xF0, transmit, receive);

    // Verify
    expect(transmit.transfers == strings{ "transmit 2", "repeat F0 3" });
    expect(receive.transfers == strings{ "receive 2", "receive 3" });
    expect(that % 1 == transmit.stops);
    expect(that % 1 == receive.stops);
    expect(that % 0U ==
           (registers.control_register2() & fake_registers::dma_enables));
  };

  "a DMA transfer without a receive buffer discards what arrives"_test = []() {
    // Setup
    fake_registers registers;
    hal::stm32_generic::spi driver(registers.words.data());
    fake_dma transmit;
    fake_dma receive;
    std::array<hal::byte, 3> const sent{};

    // Exercise
    driver.transfer(sent, {}, 0xFF, transmit, receive);

    // Verify
    expect(transmit.transfers == strings{ "transmit 3" });
    expect(receive.transfers == strings{ "discard 3" });
  };

  "a long DMA transfer is split at 65,535 bytes"_test = []() {
    // Setup
    fake_registers registers;
    hal::stm32_generic::spi driver(registers.words.data());
    fake_dma transmit;
    fake_dma receive;
    std::vector<hal::byte> const sent(70'000);

    // Exercise
    driver.transfer(sent, {}, 0xFF, transmit, receive);

    // Verify
    expect(transmit.transfers == strings{ "transmit 65535", "transmit 4465" });
    expect(receive.transfers == strings{ "discard 65535", "discard 4465" });
    // The channels are only stopped at the end
    expect(that % 1 == transmit.stops);
  };

  "a failed DMA transfer throws, and stops both channels"_test = []() {
    // Setup
    fake_registers registers;
    hal::stm32_generic::spi driver(registers.words.data());
    fake_dma transmit;
    fake_dma receive;
    receive.fails = true;
    std::array<hal::byte, 3> const sent{};

    // Exercise
    expect(throws<hal::io_error>(
      [&]() { driver.transfer(sent, {}, 0xFF, transmit, receive); }));

    // Verify
    expect(that % 1 == transmit.stops);
    expect(that % 1 == receive.stops);
    expect(that % 0U ==
           (registers.control_register2() & fake_registers::dma_enables));
  };
}
}  // namespace

int main()
{
  hal::set_waiter_provider(&provide_waiter);
  spi_test();
  transfer_test();
}
