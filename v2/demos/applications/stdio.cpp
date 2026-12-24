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

#include <cinttypes>
#include <cstdio>

module arm_mcu_demos;

import std;

import hal;

void application()
{
  // initialize_platform() connected stdin, stdout and stderr to the console.
  // With the console's interrupt, stdin sleeps until input arrives instead of
  // checking for it every millisecond.
  hal::cortex_m::connect_stdio(resources::console(),
                               resources::console_interrupt());

  std::uint32_t count = 0;
  while (true) {
    std::printf("[%" PRIu32 "] Type a line: ", count);

    std::array<char, 64> line{};
    std::size_t length = 0;
    while (true) {
      int const character = std::getchar();
      bool const end_of_line = (character == '\r' or character == '\n');
      // Skip the '\n' of a "\r\n" ending, and empty lines.
      if (end_of_line and length == 0) {
        continue;
      }
      if (end_of_line) {
        break;
      }
      if (length < line.size()) {
        line[length] = static_cast<char>(character);
        length++;
      }
    }

    std::printf("\nYou typed: %.*s\n", static_cast<int>(length), line.data());
    std::fputs("stderr works too\n", stderr);
    count++;
  }
}
