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
import hal.util;

namespace {
/// Wakes the application when the console receives bytes
class receive_waker final : public hal::serial_receive_callback
{
public:
  /// Sleep while `p_condition()` returns true, checking it after each event
  void wait_while(hal::callable<bool()> auto p_condition)
  {
    hal::notifier::scope waiting(m_notifier, hal::notifier::no_disarm{});
    while (p_condition()) {
      waiting.wait();
    }
  }

private:
  // Runs in interrupt context, so it leaves the bytes to the application
  void callback(hal::serial_event) noexcept override
  {
    m_notifier.notify();
  }

  hal::notifier m_notifier;
};
}  // namespace

/// Echoes what the console receives, and sleeps in between without polling.
void application()
{
  using namespace std::string_view_literals;

  auto console = resources::console();
  auto interrupt = resources::console_interrupt();

  receive_waker waker;
  // `idle` reports the end of a burst. `high_water` reports a long one before
  // the receive buffer is full.
  auto const subscription = interrupt->on_receive(
    waker, hal::serial_event::idle | hal::serial_event::high_water);

  hal::write(*console, "Serial interrupt demo: type something\n"sv);

  auto const receive_buffer = console->receive_buffer();
  auto position = console->receive_count();

  while (true) {
    waker.wait_while([&] { return console->receive_count() == position; });

    // Unsigned subtraction gives the number of unread bytes even when the count
    // wraps.
    auto const unread = console->receive_count() - position;
    if (unread > receive_buffer.size()) {
      hal::write(*console, "Receive buffer overrun, bytes were lost\n"sv);
      position += unread - receive_buffer.size();
      continue;
    }

    std::array<hal::byte, 32> echo{};
    auto const length = std::min<hal::usize>(unread, echo.size());
    for (hal::usize i = 0; i < length; i++) {
      // receive_buffer is a circular_span, so indexes past the end wrap around
      echo[i] = receive_buffer[position + i];
    }
    position += length;
    hal::write(*console, { std::span<hal::byte const>(echo).first(length) });
  }
}
