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
 * - `stdout` is line buffered, like a terminal on a desktop: its output goes
 *   out at each `'\n'`, when its 64 byte buffer is full, on
 *   `std::fflush(stdout)`, and before `stdin` waits for input.
 * - `stderr` is unbuffered: each character goes out at once.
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
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
std::array<hal::byte, 64> stdout_buffer{};
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
hal::usize stdout_length = 0;

int flush_stdout(FILE* /* p_file */) noexcept
{
  auto const pending =
    std::span<hal::byte const>(stdout_buffer).first(stdout_length);
  stdout_length = 0;
  if (stdio_serial == nullptr) {
    return EOF;
  }
  if (not pending.empty()) {
    stdio_serial->write(mem::scatter_span<hal::byte const>{ pending });
  }
  return 0;
}

int put_stdout(char p_character, FILE* p_file) noexcept
{
  if (stdio_serial == nullptr) {
    return EOF;
  }
  stdout_buffer[stdout_length] = static_cast<hal::byte>(p_character);
  stdout_length++;
  if (p_character == '\n' or stdout_length == stdout_buffer.size()) {
    flush_stdout(p_file);
  }
  return static_cast<unsigned char>(p_character);
}

int put_stderr(char p_character, FILE* /* p_file */) noexcept
{
  if (stdio_serial == nullptr) {
    return EOF;
  }
  std::array const byte{ static_cast<hal::byte>(p_character) };
  stdio_serial->write(
    mem::scatter_span<hal::byte const>{ std::span<hal::byte const>(byte) });
  return static_cast<unsigned char>(p_character);
}

int get_stdin(FILE* /* p_file */) noexcept
{
  if (stdio_serial == nullptr) {
    return _FDEV_ERR;
  }
  // Show a prompt before waiting for the answer to it.
  flush_stdout(nullptr);

  while (stdio_serial->receive_count() == stdin_position) {
    using namespace std::chrono_literals;
    hal::sleep_for(1ms);
  }

  auto const buffer = stdio_serial->receive_buffer();
  auto const count = stdio_serial->receive_count();
  // Unsigned subtraction stays correct when the count wraps.
  if (count - stdin_position > buffer.size()) {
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
FILE stdout_stream = {
  .unget = 0,
  .flags = _FDEV_SETUP_WRITE,
  .put = put_stdout,
  .get = nullptr,
  .flush = flush_stdout,
};
FILE stderr_stream = {
  .unget = 0,
  .flags = _FDEV_SETUP_WRITE,
  .put = put_stderr,
  .get = nullptr,
  .flush = nullptr,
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
  [[gnu::weak]] FILE* const stdout = &hal::cortex_m::stdout_stream;
  [[gnu::weak]] FILE* const stderr = &hal::cortex_m::stderr_stream;
}
#endif
