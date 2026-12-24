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

#include <cstdio>

export module hal.arm_mcu.cortex_m:stdio;

import std;

import hal;

namespace hal::cortex_m::inline v2 {
namespace {
// The serial port stdin, stdout and stderr use. Null until connect_stdio() is
// called. Only read with picolibc, below.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
[[maybe_unused]] hal::serial* stdio_serial = nullptr;

// The receive count of the next byte stdin returns. Starting at 0 makes the
// first read begin with the oldest byte still in the receive buffer.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
[[maybe_unused]] hal::usize stdin_position = 0;

/// Wakes the context that waits for stdin when the port receives bytes
class stdin_waker final : public hal::serial_receive_callback
{
public:
  [[nodiscard]] hal::notifier& notifier()
  {
    return m_notifier;
  }

private:
  void callback(hal::serial_event) noexcept override
  {
    m_notifier.notify();
  }

  hal::notifier m_notifier;
};

// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
[[maybe_unused]] constinit stdin_waker waker;

// Whether the port's interrupt wakes stdin. If not, stdin has to check the port
// itself.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
[[maybe_unused]] bool stdin_has_interrupt = false;
}  // namespace

/**
 * @brief Connect the C library's stdin, stdout and stderr to a serial port
 *
 * After this call, `std::printf()`, `std::puts()`, `std::print()` and anything
 * else that writes to `stdout` or `stderr` goes out of `p_serial`, and
 * `std::getchar()`, `std::scanf()` and anything else that reads `stdin` reads
 * from it. Before it, writes fail and their output is lost, and reads fail.
 *
 * - `stdout` and `stderr` share one 64 byte buffer, so the port gets whole
 *   lines rather than single bytes. The buffer is written out at each `'\n'`,
 *   when it's full, on `std::fflush()`, and before `stdin` waits for input.
 *   Output after the last `'\n'` is lost if the program faults first.
 * - Reading `stdin` waits until a byte arrives, sleeping 1 ms between checks
 *   with `hal::sleep_for()`. To sleep until bytes arrive instead, pass the
 *   port's interrupt too.
 * - `stdin` returns the port's received bytes in order, starting with the
 *   oldest still in its receive buffer. If more arrived than the buffer holds,
 *   the oldest were lost, and reading continues at the oldest byte still there.
 *
 * Each call replaces the previous port, and its interrupt. Connecting the same
 * port again does nothing.
 *
 * Use stdio from one context at a time. It has no lock, so output is garbled or
 * lost if a thread or an interrupt prints while another is printing. An RTOS
 * application needs its own lock around its prints, or its own streams.
 *
 * A program that never uses `stdin`, `stdout` or `stderr` links none of this
 * but what this function stores. An application that defines its own `stdin`,
 * `stdout` and `stderr` replaces these, since they're weak definitions.
 *
 * @param p_serial - the serial port to use for the rest of the program
 */
export void connect_stdio(hal::static_ref<hal::serial> p_serial)
{
  if (stdio_serial == &p_serial.get()) {
    // Starting over would make stdin repeat bytes it has already returned
    return;
  }
  // Any interrupt belongs to the previous port
  stdin_has_interrupt = false;
  stdio_serial = &p_serial.get();
  stdin_position = 0;
}

/**
 * @brief Connect stdio to a serial port, and sleep until `stdin` has input
 *
 * Does the same as `connect_stdio(p_serial)`, but reading `stdin` sleeps until
 * the port's interrupt reports received bytes, rather than checking the port
 * every millisecond. An application that only prints gains nothing from this,
 * and pays for the interrupt's code.
 *
 * This takes the port's only receive subscription for the rest of the program,
 * even if stdio is connected to another port later.
 *
 * ```cpp
 * hal::cortex_m::connect_stdio(resources::console(),
 *                              resources::console_interrupt());
 * ```
 *
 * If the interrupt belongs to another port, `stdin` still works, but can notice
 * its input up to 100 ms late.
 *
 * @param p_serial - the serial port to use for the rest of the program
 * @param p_interrupt - the receive interrupt of the same port
 * @throws hal::subscription_busy - if something has already subscribed to
 * `p_interrupt`, such as an earlier call for a port that stdio has left since.
 * Stdio is connected anyway, without the interrupt.
 * @throws hal::operation_not_supported - if `p_interrupt` can't report both
 * events of `hal::serial_event`. Stdio is connected anyway, without the
 * interrupt.
 */
export void connect_stdio(hal::static_ref<hal::serial> p_serial,
                          hal::static_ref<hal::serial_interrupt> p_interrupt)
{
  connect_stdio(p_serial);
  if (not stdin_has_interrupt) {
    p_interrupt.get().on_receive(hal::static_ref(waker),
                                 hal::serial_event::idle |
                                   hal::serial_event::high_water);
    stdin_has_interrupt = true;
  }
}
}  // namespace hal::cortex_m::inline v2

// These are picolibc's FILE objects, so they only exist with picolibc.
#if defined(__PICOLIBC__)
namespace hal::cortex_m::inline v2 {
namespace {
// picolibc hands over one character per put() call, so the characters are
// collected here and written to the port together.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
std::array<hal::byte, 64> output_buffer{};
// How much of output_buffer is waiting to be written. Always less than its
// size, since a full buffer is written out without storing its length. So the
// index put_output() reads is in bounds even if it interrupted another print.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
std::atomic<hal::usize> output_length = 0;

void write_output(hal::usize p_length)
{
  output_length.store(0, std::memory_order_relaxed);
  stdio_serial->write(
    { std::span<hal::byte const>(output_buffer).first(p_length) });
}

int flush_output(FILE* /* p_file */) noexcept
{
  if (stdio_serial == nullptr) {
    return EOF;
  }
  auto const length = output_length.load(std::memory_order_relaxed);
  if (length != 0) {
    write_output(length);
  }
  return 0;
}

int put_output(char p_character, FILE* /* p_file */) noexcept
{
  if (stdio_serial == nullptr) {
    return EOF;
  }
  auto const index = output_length.load(std::memory_order_relaxed);
  output_buffer[index] = static_cast<hal::byte>(p_character);
  auto const length = index + 1;
  if (p_character == '\n' or length == output_buffer.size()) {
    write_output(length);
  } else {
    output_length.store(length, std::memory_order_relaxed);
  }
  return static_cast<unsigned char>(p_character);
}

void wait_for_input()
{
  using namespace std::chrono_literals;
  auto const is_empty = [] {
    return stdio_serial->receive_count() == stdin_position;
  };

  if (not stdin_has_interrupt) {
    while (is_empty()) {
      hal::sleep_for(1ms);
    }
    return;
  }

  hal::notifier::scope waiting(waker.notifier(), hal::notifier::no_disarm{});
  while (is_empty()) {
    // The interrupt wakes this. The time limit is only for an interrupt that
    // belongs to another port, which never would.
    std::ignore = waiting.block_for(100ms);
  }
}

int get_stdin(FILE* /* p_file */) noexcept
{
  if (stdio_serial == nullptr) {
    return _FDEV_ERR;
  }
  // Show a prompt before waiting for the answer to it.
  flush_output(nullptr);

  wait_for_input();

  auto const buffer = stdio_serial->receive_buffer();
  auto const count = stdio_serial->receive_count();
  // When more bytes arrived than the buffer holds, the newest overwrote the
  // oldest, and only the last buffer.size() bytes are still there. Skip ahead
  // to the oldest of those. Unsigned math keeps this right when the counts
  // wrap.
  auto const unread = count - stdin_position;
  if (unread > buffer.size()) {
    stdin_position = count - buffer.size();
  }
  auto const byte = buffer[stdin_position];
  stdin_position++;
  return byte;
}

// Spelled out, since picolibc's FDEV_SETUP_STREAM leaves out `unget`, and
// Clang's extra warnings reject that in C++.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
FILE stdin_stream = {
  .unget = 0,
  .flags = _FDEV_SETUP_READ,
  .put = nullptr,
  .get = get_stdin,
  .flush = nullptr,
};
// stdout and stderr share one FILE, so their output stays in order.
FILE output_stream = {
  .unget = 0,
  .flags = _FDEV_SETUP_WRITE,
  .put = put_output,
  .get = nullptr,
  .flush = flush_output,
};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)
}  // namespace
}  // namespace hal::cortex_m::inline v2

extern "C"
{
  // picolibc defines all three in one object file, so all three are replaced
  // here: otherwise using one of the others would link that file and its
  // stdout too.
  [[gnu::weak]] FILE* const stdin = &hal::cortex_m::stdin_stream;
  [[gnu::weak]] FILE* const stdout = &hal::cortex_m::output_stream;
  [[gnu::weak]] FILE* const stderr = &hal::cortex_m::output_stream;
}
#endif
