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

#include <mutex>

module hal.arm_mcu.stm32f1;

import std;

import hal;
import hal.util;
import hal.arm_mcu.cortex_m;
import hal.arm_mcu.stm32_generic;

import :constants;
import :pin;
import :power;
import :clock;
import :dma;
import :timer;
import :adc;

namespace hal::stm32f1::inline v2 {
namespace {
/// ADC register map
struct adc_reg_t
{
  /// Number of injected channels
  static constexpr std::size_t injected_channel_length = 4;
  /// Offset: 0x00 A/D Status Register (RC/W0)
  hal::u32 volatile status;
  /// Offset: 0x04 A/D Control Register 1 (R/W)
  hal::u32 volatile control_1;
  /// Offset: 0x08 A/D Control Register 2 (R/W)
  hal::u32 volatile control_2;
  /// Offset: 0x0C A/D Sample Time Register 1 (R/W)
  hal::u32 volatile sample_time_1;
  /// Offset: 0x10 A/D Sample Time Register 2 (R/W)
  hal::u32 volatile sample_time_2;
  /// Offset: 0x14-0x20 A/D Injected Channel 0..3 Data Offset Register (R/W)
  std::array<hal::u32 volatile, injected_channel_length>
    injected_channel_data_offset;
  /// Offset: 0x24 A/D Watchdog High Threshold Register (R/W)
  hal::u32 volatile watchdog_high_threshold;
  /// Offset: 0x28 A/D Watchdog Low Threshold Register (R/W)
  hal::u32 volatile watchdog_low_threshold;
  /// Offset: 0x2C A/D Regular Sequence Register 1 (R/W)
  hal::u32 volatile regular_sequence_1;
  /// Offset: 0x30 A/D Regular Sequence Register 2 (R/W)
  hal::u32 volatile regular_sequence_2;
  /// Offset: 0x34 A/D Regular Sequence Register 3 (R/W)
  hal::u32 volatile regular_sequence_3;
  /// Offset: 0x38 A/D Injected Sequence Register (R/W)
  hal::u32 volatile injected_sequence;
  /// Offset: 0x3C-0x48 A/D Injected Data Register 0..3 (R/ )
  std::array<hal::u32 volatile, injected_channel_length> injected_data;
  /// Offset: 0x4C A/D Regular Data Register (R/ )
  hal::u32 volatile regular_data;
};

/// Bit masks for the ADC Status register
namespace adc_status_register {
/// This bit is set by hardware at the end of a group channel conversion
/// (regular or injected). It is cleared by software or by reading the
/// ADC_DR.
constexpr auto end_of_conversion = hal::bit_mask::from(1);
}  // namespace adc_status_register

/// Bit masks for the ADC Control register 2
namespace adc_control_register_2 {
/// This bit is set and cleared by software. If this bit holds a value of
/// zero and a 1 is written to it then it wakes up the ADC from Power Down
/// state. Conversion starts when this bit holds a value of 1 and a 1 is
/// written to it.
/// 0: Disable ADC conversion/calibration and go to power down mode.
/// 1: Enable ADC and to start conversion
constexpr auto ad_converter_on = hal::bit_mask::from(0);

/// This bit is set by software to start the calibration. It is reset by
/// hardware after calibration is complete.
constexpr auto ad_calibration = hal::bit_mask::from(2);

/// Request a DMA transfer at the end of each conversion. Only ADC1 and ADC3
/// can.
constexpr auto dma_enable = hal::bit_mask::from(8);

/// Put the 12-bit result in bits 15 to 4 of the data register, instead of bits
/// 11 to 0. The bits below it are 0.
constexpr auto left_align = hal::bit_mask::from(11);

/// Which event starts a conversion while `external_trigger` is set
constexpr auto external_event = hal::bit_mask::from(17, 19);
/// The `external_event` for TIM3's trigger output
constexpr u32 timer3_trigger_output = 0b100;

/// Let the selected event start conversions
constexpr auto external_trigger = hal::bit_mask::from(20);
}  // namespace adc_control_register_2

/// Bit masks for the ADC Regular Sequence register 3
namespace adc_regular_sequence_register_3 {
/// First channel conversion in regular sequence.
constexpr auto first_conversion = hal::bit_mask::from(0, 4);
}  // namespace adc_regular_sequence_register_3

/// Bit masks for the ADC Regular Data register
namespace adc_regular_data_register {
/// These bits are read only. They contain the conversion result from the
/// regular channels.
constexpr auto regular_data = hal::bit_mask::from(0, 15);
}  // namespace adc_regular_data_register

/// Maximum rated clock frequency for the stm32f1 ADC peripheral
constexpr auto max_adc_frequency = 14 * mp_units::si::unit_symbols::MHz;

/// @throws hal::operation_not_supported - if `p_id` is not `adc1` or
/// `adc2`.
uptr peripheral_to_register(peripheral p_id)
{
  switch (p_id) {
    case peripheral::adc1:
      return 0x4001'2400;
    case peripheral::adc2:
      return 0x4001'2800;
    default:
      throw hal::operation_not_supported(nullptr);
  }
}

adc_reg_t& registers_of(peripheral p_id)
{
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  return *reinterpret_cast<adc_reg_t*>(peripheral_to_register(p_id));
}

pin to_pin(adc_pins p_pin)
{
  auto const value = hal::value(p_pin);
  if (value <= 7) {
    return { .port = 'A', .pin = value };
  }
  if (value <= 9) {
    return { .port = 'B', .pin = static_cast<u8>(value - 8) };
  }
  return { .port = 'C', .pin = static_cast<u8>(value - 10) };
}

/**
 * @brief How long one conversion takes for each value of a channel's sample
 * time field, in ADC clock cycles
 *
 * The sample time (1.5, 7.5, 13.5, 28.5, 41.5, 55.5, 71.5 or 239.5 cycles,
 * RM0008 section 11.12.4) plus the 12.5 cycles of the conversion itself.
 */
constexpr std::array<u16, 8> conversion_cycles{
  14, 20, 26, 41, 54, 68, 84, 252,
};

/// The most ADC clock cycles from a trigger to the start of its conversion
/// (DS5319 table 46). The ADC ignores a trigger that comes before the previous
/// conversion is over, so each conversion needs this much more time.
constexpr u32 trigger_latency = 2;

/// Write a channel's sample time field, 0 to 7
void set_sample_time(adc_reg_t& p_reg, adc_pins p_pin, u32 p_field)
{
  // Each field is 3 bits. Channels 0 to 9 are in register 2, the rest in
  // register 1.
  constexpr u32 field_width = 3;
  constexpr u32 register_2_channels = 10;
  u32 const channel = hal::value(p_pin);
  auto& sample_time =
    (channel < register_2_channels) ? p_reg.sample_time_2 : p_reg.sample_time_1;
  auto const position = field_width * (channel % register_2_channels);
  bit_modify(sample_time)
    .insert(hal::bit_mask::from(position, position + field_width - 1U),
            p_field);
}

/// Busy wait until at least `p_ticks` full ticks of `p_clock` have passed
void wait_ticks(steady_clock& p_clock, u64 p_ticks)
{
  // The tick in progress now only partly counts, so wait one more.
  auto const end = p_clock.uptime() + p_ticks + 1;
  while (p_clock.uptime() < end) {
    continue;
  }
}

/**
 * @brief Check that a stream can use an ADC and a pin
 *
 * Runs before the stream claims its timer, so nothing needs undoing.
 *
 * @return adc_pins - `p_pin`, so a constructor can check while initializing
 * @throws hal::operation_not_supported - if `p_id` isn't `adc1`
 * @throws hal::device_or_resource_busy - if the pin is claimed
 */
adc_pins check_adc_pin(peripheral p_id, adc_pins p_pin)
{
  if (p_id != peripheral::adc1) {
    throw hal::operation_not_supported(nullptr);
  }
  if (is_pin_claimed(to_pin(p_pin))) {
    throw hal::device_or_resource_busy(nullptr);
  }
  return p_pin;
}

/// The stream that DMA1 channel 1's interrupt serves. Only one can exist, since
/// it claims the channel.
constinit adc::stream* active_stream = nullptr;

/// Runs one conversion of `p_pin` on `p_reg`. Doesn't throw.
u16 convert(adc_reg_t& p_reg, adc_pins p_pin)
{
  bit_modify(p_reg.regular_sequence_3)
    .insert<adc_regular_sequence_register_3::first_conversion>(
      hal::value(p_pin));

  // ADON is already set, so setting it again starts a conversion.
  bit_modify(p_reg.control_2).set<adc_control_register_2::ad_converter_on>();

  while (not bit_is_set<adc_status_register::end_of_conversion>(p_reg.status)) {
    continue;
  }

  // Reading the data register clears the end of conversion flag.
  auto const sample =
    bit_extract<adc_regular_data_register::regular_data>(p_reg.regular_data);

  // The result is in the top 12 bits. hal::adc16 wants its top bits repeated
  // below it, so that full scale is 0xFFFF.
  return static_cast<u16>(sample | (sample >> 12U));
}
}  // namespace

adc::adc(peripheral p_id, steady_clock& p_clock, hal::ref<basic_lock> p_lock)
  : m_lock(p_lock)
  , m_id(p_id)
{
  // Rejects unsupported peripherals before anything is claimed.
  auto& reg = registers_of(p_id);
  auto const adc_frequency = frequency(p_id);
  if (adc_frequency > max_adc_frequency) {
    throw hal::operation_not_supported(this);
  }

  claim(p_id);
  power_on(p_id);
  // Start from the reset state, whatever ran before (e.g. a bootloader) left.
  // That also means ADON is clear, so setting it below powers the ADC up
  // instead of starting a conversion.
  reset_peripheral(p_id);

  // Left aligned results are what hal::stream_adc16 wants, so DMA can store
  // them as they are.
  bit_modify(reg.control_2)
    .set<adc_control_register_2::left_align>()
    .set<adc_control_register_2::ad_converter_on>();

  // The ADC must be powered up for tSTAB (1 us, DS5319) before it converts,
  // and for at least two ADC clock cycles before calibration (RM0008 section
  // 11.4). Wait for both, each rounded up to whole clock ticks.
  auto const clock_hz =
    p_clock.frequency().numerical_value_in(hal::hertz::unit);
  auto const adc_hz = adc_frequency.numerical_value_in(hal::hertz::unit);
  auto const tstab_ticks = hal::divide<hal::rounding::ceil, u32>(
    { .num = clock_hz, .den = 1'000'000 });
  auto const two_adc_cycles_ticks = 2U * hal::divide<hal::rounding::ceil, u32>(
                                           { .num = clock_hz, .den = adc_hz });
  wait_ticks(p_clock, tstab_ticks + two_adc_cycles_ticks);

  bit_modify(reg.control_2).set<adc_control_register_2::ad_calibration>();
  while (bit_is_set<adc_control_register_2::ad_calibration>(reg.control_2)) {
    continue;
  }
}

adc::~adc()
{
  power_off(m_id);
  release(m_id);
}

u16 adc::read(adc_pins p_pin)
{
  // Waits while another context is converting. Not std::scoped_lock, which
  // libc++ built without threads doesn't provide.
  std::lock_guard const hold(*m_lock);

  // A lock that blocks keeps other contexts out, so this is only true if a
  // lock that doesn't block, such as hal::no_op_lock, let this read interrupt
  // another one. Converting would switch the channel under that read.
  if (m_converting.test_and_set(std::memory_order_acquire)) {
    throw hal::device_or_resource_busy(this);
  }
  auto const sample = convert(registers_of(m_id), p_pin);
  m_converting.clear(std::memory_order_release);
  return sample;
}

adc::channel::channel(hal::ref<adc> p_manager, adc_pins p_pin)
  : m_manager(p_manager)
  , m_pin(p_pin)
{
  auto const selected = to_pin(p_pin);
  claim_pin(selected);
  configure_pin(selected, input_analog);
}

adc::channel::~channel()
{
  auto const selected = to_pin(m_pin);
  reset_pin(selected);
  release_pin(selected);
}

upercent16 adc::channel::driver_read()
{
  return upercent16(m_manager->read(m_pin));
}

adc::stream::stream(hal::ref<adc> p_manager, adc_pins p_pin, hal::hertz p_rate)
  : m_manager(p_manager)
  , m_dma(dma_request::adc1, &handle_interrupt)
  , m_pin(check_adc_pin(p_manager->m_id, p_pin))
  // The last call that can throw, so nothing needs undoing after it
  , m_timer_index(claim_timer(peripheral::timer3))
  , m_timer(timer_address(m_timer_index))
{
  auto const selected = to_pin(m_pin);
  claim_pin(selected);
  configure_pin(selected, input_analog);
  active_stream = this;
  driver_rate(p_rate);
}

adc::stream::~stream()
{
  auto const selected = to_pin(m_pin);
  reset_pin(selected);
  release_pin(selected);
  release_timer(m_timer_index);
}

void adc::stream::driver_rate(hal::hertz p_rate)
{
  if (m_state != state::idle) {
    throw hal::device_or_resource_busy(this);
  }

  auto const clock_hz =
    frequency(peripheral::timer3).numerical_value_in(hal::hertz::unit);
  auto const adc_hz =
    frequency(peripheral::adc1).numerical_value_in(hal::hertz::unit);
  // The timer clock cycles a conversion takes, for a sample time field
  auto const conversion_ticks = [clock_hz, adc_hz](u32 p_field) {
    u64 const adc_cycles = conversion_cycles[p_field] + trigger_latency;
    return static_cast<u32>(hal::divide<hal::rounding::ceil, u64>(
      { .num = adc_cycles * clock_hz, .den = adc_hz }));
  };

  auto const fastest = clock_hz / conversion_ticks(0);
  auto const period = hal::stm32_generic::pwm_periods(
    { .clock_hz = clock_hz,
      .frequency_hz =
        std::min(p_rate.numerical_value_in(hal::hertz::unit), fastest) });
  m_timer.period(period);

  // The longest sample time whose conversion ends before the next one starts
  u32 field = conversion_cycles.size() - 1U;
  while ((field > 0) and (conversion_ticks(field) > m_timer.period_cycles())) {
    field--;
  }
  set_sample_time(registers_of(peripheral::adc1), m_pin, field);

  // NOTE: Safe to cast without narrowing: a conversion takes at most 254 ADC
  // clock cycles, and the timer clock is at most 128 times faster.
  m_conversion_counts = static_cast<u16>(hal::divide<hal::rounding::ceil, u32>(
    { .num = conversion_ticks(field), .den = period.prescaler }));
}

hal::hertz adc::stream::driver_rate()
{
  auto const clock_hz =
    frequency(peripheral::timer3).numerical_value_in(hal::hertz::unit);
  return hal::divide<hal::rounding::round, u32>(
           { .num = clock_hz, .den = m_timer.period_cycles() }) *
         hal::hertz::unit;
}

void adc::stream::driver_read_blocks(block_supplier& p_supplier)
{
  // The supplier called this during a stream. Checked before taking the lock,
  // which this context already holds then.
  if (m_state != state::idle) {
    throw hal::device_or_resource_busy(this);
  }
  std::lock_guard const hold(*m_manager->m_lock);
  // See adc::read()
  if (m_manager->m_converting.test_and_set(std::memory_order_acquire)) {
    throw hal::device_or_resource_busy(this);
  }
  hal::notifier::scope operation(m_notifier, [this]() noexcept {
    stop();
    m_manager->m_converting.clear(std::memory_order_release);
  });
  m_full_blocks = 0;
  m_ended = false;
  m_state = state::running;

  auto filling = p_supplier.next({});
  if (filling.empty()) {
    return;
  }
  auto upcoming = p_supplier.next({});
  store_upcoming(upcoming);
  start(filling);

  for (u32 passed_back = 0; true; passed_back++) {
    while ((m_full_blocks == passed_back) and (m_state == state::running)) {
      operation.block();
    }
    if (m_state == state::lost_sample) {
      throw hal::io_error(this);
    }

    auto const next = p_supplier.next(filling);
    if (upcoming.empty()) {
      return;
    }
    filling = upcoming;
    upcoming = {};
    if (not m_ended) {
      store_upcoming(next);
      upcoming = next;
    }
  }
}

void adc::stream::store_upcoming(std::span<u16> p_block)
{
  hal::cortex_m::interrupt_mask_guard const masked;
  if (p_block.empty()) {
    m_ended = true;
  } else if (m_state == state::starved) {
    throw hal::io_error(this);
  } else {
    m_upcoming = p_block;
  }
}

void adc::stream::start(std::span<u16> p_first)
{
  auto& reg = registers_of(peripheral::adc1);
  bit_modify(reg.regular_sequence_3)
    .insert<adc_regular_sequence_register_3::first_conversion>(
      hal::value(m_pin));
  // Its pulse does nothing, since external_trigger isn't set yet
  m_timer.reset();
  m_dma.receive(reg.regular_data, p_first, m_notifier);
  // Connect TIM3 to the ADC: each pulse on the timer's trigger output (TRGO)
  // starts a conversion, and DMA stores its result.
  bit_modify(reg.control_2)
    .set<adc_control_register_2::dma_enable>()
    .insert<adc_control_register_2::external_event>(
      adc_control_register_2::timer3_trigger_output)
    .set<adc_control_register_2::external_trigger>();
  m_timer.start();
}

void adc::stream::handle_interrupt() noexcept
{
  active_stream->finish_block();
}

void adc::stream::finish_block() noexcept
{
  auto const failed = m_dma.failed();
  // An interrupt that was already waiting when the stream stopped, or when the
  // transfer it was for had been handled
  if ((m_state != state::running) or
      ((m_dma.remaining() != 0) and not failed)) {
    return;
  }

  auto& reg = registers_of(peripheral::adc1);
  if (failed) {
    m_dma.stop();
    m_state = state::lost_sample;
  } else if (not m_upcoming.empty()) {
    m_full_blocks = m_full_blocks + 1;
    // A conversion that ended before the DMA channel was ready for it. The
    // next one may have replaced its result already.
    if (bit_is_set<adc_status_register::end_of_conversion>(reg.status)) {
      m_dma.stop();
      m_state = state::lost_sample;
    } else {
      // Can't throw: no STM32F1 has enough RAM for a block longer than
      // max_dma_length.
      m_dma.receive(
        reg.regular_data, std::exchange(m_upcoming, {}), m_notifier);
    }
  } else {
    m_full_blocks = m_full_blocks + 1;
    m_dma.stop();
    m_state = m_ended ? state::finished : state::starved;
  }
  m_notifier.notify();
}

void adc::stream::stop() noexcept
{
  {
    hal::cortex_m::interrupt_mask_guard const masked;
    m_dma.stop();
    m_upcoming = {};
    m_state = state::idle;
  }
  auto& reg = registers_of(peripheral::adc1);
  bit_modify(reg.control_2)
    .clear<adc_control_register_2::dma_enable>()
    .clear<adc_control_register_2::external_event>()
    .clear<adc_control_register_2::external_trigger>();
  // The timer's last pulse may have started a conversion that nobody wants.
  m_timer.stop_after(m_conversion_counts);
  // Reading the result clears the end of conversion flag, so the next read of
  // any channel doesn't take it for its own.
  [[maybe_unused]] u32 const unwanted = reg.regular_data;
}
}  // namespace hal::stm32f1::inline v2
