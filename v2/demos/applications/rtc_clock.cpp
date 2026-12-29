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

// Compares the RTC with the platform's steady clock once a second. They have
// different oscillators, so the difference slowly grows.

module;

#include <cinttypes>

module arm_mcu_demos;

import std;

import hal;
import hal.util;

namespace {
/// Microseconds since `p_start` on a clock
std::uint64_t microseconds_since(hal::steady_clock& p_clock,
                                 std::uint64_t p_start)
{
  std::uint64_t const ticks = p_clock.uptime() - p_start;
  std::uint64_t const hz =
    p_clock.frequency().numerical_value_in(hal::hertz::unit);
  return (ticks * 1'000'000U) / hz;
}
}  // namespace

void application()
{
  using namespace std::chrono_literals;

  std::puts("Waiting for the RTC's crystal to start...");
  auto rtc = resources::rtc_clock();
  auto reference = resources::clock();

  auto const rtc_start = rtc->uptime();
  auto const reference_start = reference->uptime();

  while (true) {
    hal::sleep_for(1s);
    auto const rtc_us = microseconds_since(*rtc, rtc_start);
    auto const reference_us = microseconds_since(*reference, reference_start);
    auto const difference = static_cast<std::int64_t>(rtc_us) -
                            static_cast<std::int64_t>(reference_us);
    std::printf("rtc %10" PRIu64 " us, reference %10" PRIu64
                " us, difference %" PRId64 " us\n",
                rtc_us,
                reference_us,
                difference);
  }
}
