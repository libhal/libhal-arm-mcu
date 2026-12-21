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
// The serial port that stdout and stderr write to. Null until
// connect_stdio() is called. Only read with picolibc, below.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
[[maybe_unused]] hal::serial* stdio_serial = nullptr;
}  // namespace

/**
 * @brief Send the C library's stdout and stderr to a serial port
 *
 * After this call, `std::printf()`, `std::puts()`, `std::print()` and
 * anything else that writes to `stdout` or `stderr` goes out of `p_serial`.
 * Before it, those writes fail and their output is lost. Reading from `stdin`
 * always fails.
 *
 * A program that never writes to `stdout` links none of this but the pointer
 * this function stores. An application that defines its own `stdin`,
 * `stdout` and `stderr` replaces these, since they're weak definitions.
 *
 * Each character is a separate `write()` call, so output is only as fast as
 * the port accepts single bytes.
 *
 * @param p_serial - the serial port to write to for the rest of the program
 */
export void connect_stdio(hal::static_ref<hal::serial> p_serial)
{
  stdio_serial = &p_serial.get();
}
}  // namespace hal::cortex_m

// These are picolibc's FILE objects, so they only exist with picolibc.
#if defined(__PICOLIBC__)
namespace hal::cortex_m {
namespace {
int write_to_serial(char p_character, FILE* /* p_file */) noexcept
{
  if (stdio_serial == nullptr) {
    return EOF;
  }
  std::array const byte{ static_cast<hal::byte>(p_character) };
  stdio_serial->write(
    mem::scatter_span<hal::byte const>{ std::span<hal::byte const>(byte) });
  return static_cast<unsigned char>(p_character);
}

// Spelled out, since picolibc's FDEV_SETUP_STREAM leaves out `unget`, and
// Clang's extra warnings reject that in C++.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
FILE serial_stream = {
  .unget = 0,
  .flags = _FDEV_SETUP_WRITE,
  .put = write_to_serial,
  .get = nullptr,
  .flush = nullptr,
};
}  // namespace
}  // namespace hal::cortex_m

extern "C"
{
  // picolibc defines all three in one object file, so all three are replaced
  // here: otherwise using one of the others would link that file and its
  // stdout too.
  [[gnu::weak]] FILE* const stdin = &hal::cortex_m::serial_stream;
  [[gnu::weak]] FILE* const stdout = &hal::cortex_m::serial_stream;
  [[gnu::weak]] FILE* const stderr = &hal::cortex_m::serial_stream;
}
#endif
