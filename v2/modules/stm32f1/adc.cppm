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

export module hal.arm_mcu.stm32f1:adc;

import std;

import hal;
import hal.util;
import hal.arm_mcu.stm32_generic;

import :constants;
import :dma;

namespace hal::stm32f1 {

/**
 * @brief Analog input pins available to `adc1` and `adc2`
 */
export enum class adc_pins : hal::u8
{
  pa0 = 0,
  pa1 = 1,
  pa2 = 2,
  pa3 = 3,
  pa4 = 4,
  pa5 = 5,
  pa6 = 6,
  pa7 = 7,
  pb0 = 8,
  pb1 = 9,
  pc0 = 10,
  pc1 = 11,
  pc2 = 12,
  pc3 = 13,
  pc4 = 14,
  pc5 = 15,
};

/**
 * @brief STM32F1 ADC peripheral manager
 *
 * Owns one of the STM32F1's ADC hardware blocks and keeps it powered for as
 * long as the manager lives. Construct an `adc::channel` from it for each
 * analog input pin that is read one sample at a time, and an `adc::stream` for
 * a pin that is sampled at a steady rate. They all share the one converter,
 * which runs one conversion at a time. Only `adc1` and `adc2` are supported.
 *
 * Every read holds the manager's lock until it is done, so channels read from
 * different contexts (RTOS threads, or a thread and an interrupt) take turns.
 * If everything is read from one context, pass a `hal::no_op_lock`. A read
 * that interrupts another read of the same ADC then throws
 * `hal::device_or_resource_busy` instead of switching the channel under it.
 *
 * ```cpp
 * static hal::no_op_lock single_context;
 * static hal::stm32f1::adc adc1(
 *   hal::stm32f1::peripheral::adc1, clock, single_context);
 * static hal::stm32f1::adc::channel battery(adc1,
 *                                          hal::stm32f1::adc_pins::pa0);
 * static hal::stm32f1::adc::channel throttle(adc1,
 *                                           hal::stm32f1::adc_pins::pb1);
 * ```
 */
export class adc
{
public:
  class channel;
  class stream;

  /**
   * @brief Claim an ADC peripheral, power it on, and calibrate it
   *
   * The peripheral is powered off and released when the manager is
   * destroyed. The manager must outlive every channel and stream constructed
   * from it.
   *
   * @param p_id - which ADC peripheral to manage. Must be `adc1` or `adc2`.
   * @param p_clock - times the converter's power-up before calibration. It
   * is only used during construction, so it needn't outlive the manager.
   * @param p_lock - lock held for each read. A channel's read takes a few
   * microseconds, and a stream's read takes as long as its buffer needs to
   * fill. It must outlive the manager. If an interrupt reads this ADC, the
   * lock must be safe to take from that interrupt, which most RTOS mutexes
   * aren't. Use `hal::no_op_lock` if everything is read from one context.
   * @throws hal::operation_not_supported - if `p_id` is not `adc1` or
   * `adc2`, or if the ADC clock is faster than its maximum rated frequency of
   * 14 MHz.
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * peripheral (see `claim()`), for example a second `adc` for it.
   */
  adc(peripheral p_id,
      steady_clock& p_clock,
      hal::ref<basic_lock> p_lock [[clang::lifetimebound]]);

  adc(adc const&) = delete;
  adc& operator=(adc const&) = delete;
  adc(adc&&) = delete;
  adc& operator=(adc&&) = delete;

  /// Power off the peripheral
  ~adc();

private:
  /// @throws hal::device_or_resource_busy - if another read of this ADC is
  /// in progress, which only a lock that doesn't block lets through
  [[nodiscard]] u16 read(adc_pins p_pin);

  hal::ref<basic_lock> m_lock;
  peripheral m_id;
  /// Set while a read is converting
  std::atomic_flag m_converting;
};

/**
 * @brief An analog input pin sampled by an STM32F1 ADC
 *
 * Each read starts a conversion and waits for it to finish, without
 * interrupts. If the manager's lock doesn't block, such as a
 * `hal::no_op_lock`, a read that interrupts another read of the same ADC
 * throws `hal::device_or_resource_busy`.
 */
class adc::channel final : public hal::adc16
{
public:
  /**
   * @brief Claim an analog input pin of an ADC
   *
   * Claims the pin and sets it to analog input mode.
   *
   * @param p_manager - the ADC that samples the pin. It must outlive the
   * channel.
   * @param p_pin - analog input pin to sample
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * pin
   */
  channel(hal::ref<adc> p_manager [[clang::lifetimebound]], adc_pins p_pin);

  channel(channel const&) = delete;
  channel& operator=(channel const&) = delete;
  channel(channel&&) = delete;
  channel& operator=(channel&&) = delete;

  /// Return the pin to its reset state and release it
  ~channel();

private:
  u16 driver_read() override;

  hal::ref<adc> m_manager;
  adc_pins m_pin;
};

/**
 * @brief An analog input pin sampled at a steady rate by the STM32F1's ADC1
 *
 * TIM3 starts each conversion and DMA1 channel 1 stores the result, so the
 * spacing of the samples doesn't depend on the CPU, and the calling context
 * sleeps while a block fills. The stream claims both for as long as it lives,
 * so there can only be one, and TIM3 can't be used for anything else.
 *
 * ```cpp
 * using namespace mp_units::si::unit_symbols;
 *
 * static hal::stm32f1::adc::stream microphone(
 *   adc1, hal::stm32f1::adc_pins::pb0, 16 * kHz);
 * std::array<hal::u16, 512> samples{};
 * microphone.read(samples);
 * ```
 *
 * # Rate
 *
 * The fastest rate is one sample every 16 ADC clock cycles: 750 kHz from a
 * 12 MHz ADC clock. The slowest is the timer's longest period, about 60 s from
 * a 72 MHz timer clock. Rates outside of that run at the closest end.
 *
 * A conversion starts on an ADC clock edge, so if the sample period isn't a
 * whole number of ADC clock cycles, each sample can be up to one cycle away
 * from its exact time. This doesn't add up over a read.
 *
 * Each conversion connects the pin to the converter for a while before
 * measuring it. At slower rates the stream makes that time longer, up to 239.5
 * ADC clock cycles, which measures signals with a high source impedance more
 * accurately.
 *
 * # Going from one block to the next
 *
 * The DMA interrupt has one sample period to start the upcoming block. If
 * another interrupt holds it up for longer, or the rate is too fast for it,
 * `read_blocks()` throws `hal::io_error`.
 */
class adc::stream final : public hal::stream_adc16
{
public:
  /**
   * @brief Claim an analog input pin, TIM3 and DMA1 channel 1
   *
   * Sets the pin to analog input mode. No conversions run until a read.
   *
   * @param p_manager - the ADC that samples the pin. Must manage `adc1`, the
   * only one with DMA that the manager supports. It must outlive the stream.
   * @param p_pin - analog input pin to sample
   * @param p_rate - how many samples to take per second, see `rate()`
   * @throws hal::operation_not_supported - if `p_manager` doesn't manage
   * `adc1`
   * @throws hal::device_or_resource_busy - if another driver has claimed the
   * pin, TIM3 or DMA1 channel 1
   */
  stream(hal::ref<adc> p_manager [[clang::lifetimebound]],
         adc_pins p_pin,
         hal::hertz p_rate);

  stream(stream const&) = delete;
  stream& operator=(stream const&) = delete;
  stream(stream&&) = delete;
  stream& operator=(stream&&) = delete;

  /// Return the pin to its reset state and release it, TIM3 and the DMA
  /// channel
  ~stream();

private:
  /// What the stream is doing
  enum class state : u8
  {
    idle,
    /// Filling blocks
    running,
    /// The last block is full, and the supplier had ended the stream
    finished,
    /// A block is full, and the supplier hasn't returned the next one
    starved,
    /// The hardware lost a sample
    lost_sample,
  };

  void driver_rate(hal::hertz p_rate) override;
  hal::hertz driver_rate() override;
  void driver_read_blocks(block_supplier& p_supplier) override;

  /// Set up the ADC and the timer, and fill the first block
  void start(std::span<u16> p_first);
  /// Stop starting conversions, and wait for one that already started
  void stop() noexcept;
  /// Store the supplier's next block for the interrupt, or the end of the
  /// stream if it's empty
  void store_upcoming(std::span<u16> p_block);
  /// DMA1 channel 1's interrupt
  static void handle_interrupt() noexcept;
  void finish_block() noexcept;

  hal::ref<adc> m_manager;
  dma_channel m_dma;
  hal::notifier m_notifier;
  adc_pins m_pin;
  /// TIM3's index, from `claim_timer()`
  u8 m_timer_index;
  state volatile m_state = state::idle;
  /// The supplier ended the stream, so there is no block after `m_upcoming`
  bool volatile m_ended = false;
  hal::stm32_generic::trigger_timer m_timer;
  /// The block the interrupt starts when the one being filled is full. Empty
  /// if there isn't one.
  std::span<u16> m_upcoming;
  /// Blocks filled since the stream started
  u32 volatile m_full_blocks = 0;
  /// How far TIM3 counts during one conversion
  u16 m_conversion_counts = 0;
};
}  // namespace hal::stm32f1
