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

// Throws an exception that nothing catches. The terminate handler in main.cpp
// prints the calls that led to it, which llvm-symbolizer turns into file and
// line numbers:
//
//   llvm-symbolizer --obj=stacktrace.elf --inlines 0x8001a3e 0x80020f2 ...

module arm_mcu_demos;

import hal;

namespace {
// Each level does something after its call, so the compiler can't turn the
// call into a jump, which would leave that level out of the trace.
int volatile levels_returned = 0;

[[gnu::noinline]] void read_sensor()
{
  throw hal::io_error(nullptr);
}

[[gnu::noinline]] void update_controller()
{
  read_sensor();
  levels_returned = levels_returned + 1;
}

[[gnu::noinline]] void run_control_loop()
{
  update_controller();
  levels_returned = levels_returned + 1;
}
}  // namespace

void application()
{
  run_control_loop();
}
