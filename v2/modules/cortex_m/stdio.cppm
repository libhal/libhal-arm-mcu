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

namespace hal::cortex_m {
namespace {
// The serial port stdin, stdout and stderr use. Null until connect_stdio() is
// called. Only read with picolibc, below.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
[[maybe_unused]] hal::serial* stdio_serial = nullptr;

// The receive count of the next byte stdin returns. Starting at 0 makes the
// first read begin with the oldest byte still in the receive buffer.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
[[maybe_unused]] hal::usize stdin_position = 0;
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
 * - Reading `stdin` waits until a byte arrives, sleeping between checks with
 *   `hal::sleep_for()`. It returns the port's received bytes in order,
 *   starting with the oldest still in its receive buffer. If more arrived
 *   than the buffer holds, the oldest were lost, and reading continues at the
 *   oldest byte still there.
 *
 * Each call replaces the previous port.
 *
 * A program that never uses `stdin`, `stdout` or `stderr` links none of this
 * but what this function stores. An application that defines its own `stdin`,
 * `stdout` and `stderr` replaces these, since they're weak definitions.
 *
 * @param p_serial - the serial port to use for the rest of the program
 */
export void connect_stdio(hal::static_ref<hal::serial> p_serial)
{
  stdio_serial = &p_serial.get();
  stdin_position = 0;
}
}  // namespace hal::cortex_m

// These are picolibc's FILE objects, so they only exist with picolibc.
#if defined(__PICOLIBC__)
namespace hal::cortex_m {
namespace {
// picolibc hands over one character per put() call, so the characters are
// collected here and written to the port together.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
std::array<hal::byte, 64> output_buffer{};
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
hal::usize output_length = 0;

int flush_output(FILE* /* p_file */) noexcept
{
  auto const pending =
    std::span<hal::byte const>(output_buffer).first(output_length);
  output_length = 0;
  if (stdio_serial == nullptr) {
    return EOF;
  }
  if (not pending.empty()) {
    stdio_serial->write({ pending });
  }
  return 0;
}

int put_output(char p_character, FILE* p_file) noexcept
{
  if (stdio_serial == nullptr) {
    return EOF;
  }
  output_buffer[output_length] = static_cast<hal::byte>(p_character);
  output_length++;
  if (p_character == '\n' or output_length == output_buffer.size()) {
    flush_output(p_file);
  }
  return static_cast<unsigned char>(p_character);
}

int get_stdin(FILE* /* p_file */) noexcept
{
  if (stdio_serial == nullptr) {
    return _FDEV_ERR;
  }
  // Show a prompt before waiting for the answer to it.
  flush_output(nullptr);

  while (stdio_serial->receive_count() == stdin_position) {
    using namespace std::chrono_literals;
    hal::sleep_for(1ms);
  }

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
}  // namespace hal::cortex_m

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
