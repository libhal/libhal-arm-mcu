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
  // Creating the console also connects stdout to it.
  [[maybe_unused]] auto console = resources::console();

  std::uint32_t count = 0;
  while (true) {
    using namespace std::chrono_literals;
    std::printf("Hello from printf: %" PRIu32 "\n", count);
    count++;
    hal::sleep_for(1s);
  }
}
