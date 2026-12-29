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

module hal.arm_mcu.stm32f1;

import std;

import hal;
import hal.util;

import :clock;
import :constants;
import :power;
import :rtc_clock;

// The section numbers in this file are from ST's reference manual, RM0008.

namespace hal::stm32f1::inline v2 {
namespace {
/// Base address of the RTC, from the memory map in section 3.3
// NOLINTNEXTLINE(performance-no-int-to-ptr)
auto* const rtc = reinterpret_cast<rtc_registers*>(0x4000'2800);

/// Bits of the control register low, CRL (section 18.4.2)
struct rtc_control
{
  /// RTOFF: the last write to the registers has finished
  static constexpr auto write_finished = bit_mask::from<5>();
  /// CNF: while it's 1, the prescaler and the counter can be written
  static constexpr auto configure = bit_mask::from<4>();
  /// RSF: the registers show the RTC's current values
  static constexpr auto synchronized = bit_mask::from<3>();
};
}  // namespace

u64 read_rtc_ticks(rtc_registers const& p_registers)
{
  // The prescaler counts down from this value to 0, then starts over
  constexpr u32 prescaler_start = rtc_ticks_per_count - 1;

  while (true) {
    // The registers can change between two reads. The prescaler changes every
    // tick, so if it's the same before and after reading the counter, then all
    // of the values are from the same tick. A tick is far longer than these
    // reads, so this repeats at most once, unless an interrupt runs in between.
    u32 const prescaler = p_registers.divl;
    u32 const count_high = p_registers.cnth;
    u32 const count_low = p_registers.cntl;
    if (p_registers.divl != prescaler) {
      continue;
    }

    // The counter goes up one tick after the prescaler starts over (figure
    // 180):
    //
    //   prescaler:    1      0  32767  32766  32765
    //   counter:      6      6      6      7      7
    //   ticks:    32765  32766  32767      0      1
    //
    // So 32767 is the last tick of a count, and 32766 is the first.
    u32 const ticks = ((prescaler_start - 1) - prescaler) & prescaler_start;
    u32 const count = (count_high << 16U) | count_low;
    return (static_cast<u64>(count) * rtc_ticks_per_count) + ticks;
  }
}

rtc_clock::rtc_clock(hal::time_duration p_time_limit)
  : rtc_clock(claim_rtc())
{
  using namespace std::chrono_literals;

  // Step 1. Wait until the registers can be used, which takes one tick of the
  //         RTC's clock. There are no ticks until its source has started.
  //         (section 18.3.3)
  bit_modify(rtc->crl).clear(rtc_control::synchronized);
  wait_for(rtc_control::synchronized, p_time_limit);

  // Step 2. Set the prescaler and the counter. The RTC applies the new values
  //         when the configure bit is cleared. (section 18.3.4)
  bit_modify(rtc->crl).set(rtc_control::configure);
  rtc->prlh = 0;
  rtc->prll = rtc_ticks_per_count - 1;
  rtc->cnth = 0;
  rtc->cntl = 0;
  bit_modify(rtc->crl).clear(rtc_control::configure);

  // The write takes a few ticks, far less than this
  constexpr auto write_time_limit = 10ms;
  wait_for(rtc_control::write_finished, write_time_limit);

  // Step 3. The prescaler now starts at the value that belongs to the end of a
  //         count (see read_rtc_ticks()). Wait until it has changed, or the
  //         first uptime() could be 32767 and the next one 0.
  hal::sleep_for(1ms);
}

rtc_clock::rtc_clock(claimed_rtc)
{
}

rtc_clock::~rtc_clock()
{
  release(peripheral::rtc);
}

rtc_clock::claimed_rtc rtc_clock::claim_rtc()
{
  if (stm32f1::frequency(peripheral::rtc) <= 0 * mp_units::si::hertz) {
    throw hal::operation_not_supported(nullptr);
  }
  claim(peripheral::rtc);
  return {};
}

void rtc_clock::wait_for(hal::bit_mask p_flag, hal::time_duration p_time_limit)
{
  using namespace std::chrono_literals;

  constexpr hal::time_duration check_period = 1ms;
  auto waited = hal::time_duration::zero();
  while (not bit_extract(p_flag, rtc->crl)) {
    if (waited >= p_time_limit) {
      throw hal::timed_out(this);
    }
    hal::sleep_for(check_period);
    waited += check_period;
  }
}

hal::hertz rtc_clock::driver_frequency()
{
  return stm32f1::frequency(peripheral::rtc);
}

u64 rtc_clock::driver_uptime()
{
  return read_rtc_ticks(*rtc);
}
}  // namespace hal::stm32f1::inline v2
