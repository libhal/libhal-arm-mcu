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

#include <cstddef>  // offsetof

module hal.arm_mcu.stm32f1;

import std;

import hal;
import hal.util;
import hal.arm_mcu.cortex_m;

import :constants;
import :pin;
import :power;
import :clock;
import :usb;

namespace hal::stm32f1::inline v2 {
namespace {
/// Register map for the USB peripheral (RM0008 section 23.5)
struct usb_reg_t
{
  /// EP0R to EP7R
  std::array<u32 volatile, usb::endpoint_count> epr;
  std::array<u32, 8> reserved;
  u32 volatile cntr;
  u32 volatile istr;
  u32 volatile fnr;
  u32 volatile daddr;
  u32 volatile btable;
};

static_assert(offsetof(usb_reg_t, cntr) == 0x40);
static_assert(offsetof(usb_reg_t, btable) == 0x50);

// NOLINTNEXTLINE(performance-no-int-to-ptr)
auto* const usb_reg = reinterpret_cast<usb_reg_t*>(0x4000'5C00);

/// Bit masks for the CNTR register
struct control
{
  static constexpr auto force_reset = bit_mask::from<0>();
  static constexpr auto power_down = bit_mask::from<1>();
  static constexpr auto force_suspend = bit_mask::from<3>();
  static constexpr auto resume_request = bit_mask::from<4>();
  static constexpr auto reset_interrupt = bit_mask::from<10>();
  static constexpr auto suspend_interrupt = bit_mask::from<11>();
  static constexpr auto wakeup_interrupt = bit_mask::from<12>();
  static constexpr auto transfer_interrupt = bit_mask::from<15>();
};

/// Bit masks for the ISTR register
struct interrupt_status
{
  static constexpr auto endpoint_id = bit_mask::from<0, 3>();
  static constexpr auto reset = bit_mask::from<10>();
  static constexpr auto suspend = bit_mask::from<11>();
  static constexpr auto wakeup = bit_mask::from<12>();
  static constexpr auto transfer = bit_mask::from<15>();
};

/// Bit mask for the DADDR register's enable function bit, above the address
constexpr auto enable_function = bit_mask::from<7>();

/// Bit masks for the EPnR registers
struct endpoint_register
{
  static constexpr auto address = bit_mask::from<0, 3>();
  static constexpr auto transmit_status = bit_mask::from<4, 5>();
  static constexpr auto transmit_toggle = bit_mask::from<6>();
  static constexpr auto transmit_complete = bit_mask::from<7>();
  static constexpr auto kind = bit_mask::from<8>();
  static constexpr auto type = bit_mask::from<9, 10>();
  static constexpr auto setup = bit_mask::from<11>();
  static constexpr auto receive_status = bit_mask::from<12, 13>();
  static constexpr auto receive_toggle = bit_mask::from<14>();
  static constexpr auto receive_complete = bit_mask::from<15>();
};

/// EPnR EP_TYPE values
enum class endpoint_type : u8
{
  bulk = 0b00,
  control = 0b01,
  interrupt = 0b11,
};

/// EPnR STAT_TX and STAT_RX values
enum class endpoint_status : u8
{
  disabled = 0b00,
  stall = 0b01,
  nak = 0b10,
  valid = 0b11,
};

/// One endpoint's entry in the buffer table. The CPU sees each 16-bit word of
/// packet memory in the low half of a 32-bit word.
struct buffer_descriptor
{
  u32 volatile transmit_address;
  u32 volatile transmit_count;
  u32 volatile receive_address;
  u32 volatile receive_count;
};

constexpr std::uintptr_t packet_memory_address = 0x4000'6000;
/// Packet memory size as USB sees it, in bytes
constexpr u16 packet_memory_size = 512;
/// The buffer table sits at the start of packet memory
constexpr u16 buffer_table_size = usb::endpoint_count * 8;
constexpr u8 control_packet_size = 64;
/// Where pair packets start: after the table and the control endpoint's two
/// packets
constexpr u16 first_pair_address =
  buffer_table_size + (2 * control_packet_size);
/// The COUNTn_RX bits that hold how many bytes arrived
constexpr u32 received_count_mask = 0x3FF;

buffer_descriptor& descriptor(u8 p_endpoint)
{
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  return reinterpret_cast<buffer_descriptor*>(
    packet_memory_address)[p_endpoint];
}

/// Word `p_address / 2` of packet memory holds bytes `p_address` and
/// `p_address + 1`
u32 volatile* packet_memory(u32 p_address)
{
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  return reinterpret_cast<u32 volatile*>(packet_memory_address) +
         (p_address / 2U);
}

/**
 * The COUNTn_RX value that sets an endpoint's receive buffer size (RM0008
 * section 23.5.3). Up to 62 bytes, it counts 2-byte blocks. Above that, it
 * counts 32-byte blocks, less one.
 */
constexpr u32 receive_size_field(u32 p_size)
{
  if (p_size > 62) {
    return (1U << 15U) | (((p_size / 32U) - 1U) << 10U);
  }
  return (p_size / 2U) << 10U;
}

static_assert(receive_size_field(8) == 0x1000);
static_assert(receive_size_field(16) == 0x2000);
static_assert(receive_size_field(32) == 0x4000);
static_assert(receive_size_field(64) == 0x8400);

/// EPnR bits a write must give their current value: address, kind and type
constexpr u32 endpoint_kept_bits = endpoint_register::address.value<u32>() |
                                   endpoint_register::kind.value<u32>() |
                                   endpoint_register::type.value<u32>();
/// EPnR transfer complete flags. They clear on a 0 and ignore a 1.
constexpr u32 endpoint_flags =
  endpoint_register::transmit_complete.value<u32>() |
  endpoint_register::receive_complete.value<u32>();

/**
 * Flip the status and data toggle bits of `p_epr` set in `p_toggle`
 *
 * Those bits flip on a 1 and ignore a 0. Both transfer complete flags are
 * written as 1, so a transfer that completes meanwhile isn't lost.
 */
void write_endpoint(u32 volatile& p_epr, u32 p_toggle) noexcept
{
  p_epr = (p_epr & endpoint_kept_bits) | endpoint_flags | p_toggle;
}

/// Clear one EPnR transfer complete flag, leaving the other one and the
/// toggle bits as they are
template<bit_mask Flag>
void clear_flag(u8 p_endpoint) noexcept
{
  auto& epr = usb_reg->epr[p_endpoint];
  epr = (epr & endpoint_kept_bits) | (endpoint_flags & ~Flag.value<u32>());
}

/// The bits to flip to move the `Field` status of `p_epr` to `p_status`
template<bit_mask Field>
u32 status_toggle(u32 p_epr, endpoint_status p_status) noexcept
{
  auto const current = bit_extract<Field>(p_epr);
  return bit_value(0U).insert<Field>(current ^ value(p_status)).get();
}

template<bit_mask Field>
void set_status(u8 p_endpoint, endpoint_status p_status) noexcept
{
  write_endpoint(usb_reg->epr[p_endpoint],
                 status_toggle<Field>(usb_reg->epr[p_endpoint], p_status));
}

template<bit_mask Field>
[[nodiscard]] bool has_status(u8 p_endpoint, endpoint_status p_status) noexcept
{
  return bit_extract<Field>(usb_reg->epr[p_endpoint]) == value(p_status);
}

/// Reset the IN half: data toggle 0, NAK, no packet waiting
void reset_transmit(u8 p_endpoint) noexcept
{
  using reg = endpoint_register;
  auto const epr = usb_reg->epr[p_endpoint];
  write_endpoint(
    usb_reg->epr[p_endpoint],
    (epr & reg::transmit_toggle.value<u32>()) |
      status_toggle<reg::transmit_status>(epr, endpoint_status::nak));
  descriptor(p_endpoint).transmit_count = 0;
}

/// Reset the OUT half: data toggle 0, ready to receive
void reset_receive(u8 p_endpoint) noexcept
{
  using reg = endpoint_register;
  auto const epr = usb_reg->epr[p_endpoint];
  write_endpoint(
    usb_reg->epr[p_endpoint],
    (epr & reg::receive_toggle.value<u32>()) |
      status_toggle<reg::receive_status>(epr, endpoint_status::valid));
}

constinit usb* s_usb = nullptr;

void notify_bus_event(hal::usb::bus_event_callback* p_callback,
                      hal::usb::bus_event p_event) noexcept
{
  if (p_callback != nullptr) {
    p_callback->callback(p_event);
  }
}
}  // namespace

usb::usb()
{
  using namespace std::chrono_literals;
  using namespace mp_units::si::unit_symbols;

  if (frequency(peripheral::usb) != 48 * MHz) {
    throw hal::operation_not_supported(this);
  }
  // Claim everything or nothing: check first, so a claim that succeeds is
  // never left behind by one that throws.
  if (is_claimed(peripheral::usb) or is_claimed(peripheral::can1) or
      is_pin_claimed(pa11) or is_pin_claimed(pa12)) {
    throw hal::device_or_resource_busy(this);
  }
  claim(peripheral::usb);
  claim(peripheral::can1);
  claim_pin(pa11);
  claim_pin(pa12);

  // Boards with a fixed pull-up on D+ never tell the host when this chip
  // resets, so the host keeps the old enumeration and never sends a bus reset.
  // Hold D+ low long enough for the host to see a detach (USB 2.0 section
  // 7.1.7.3), then hand the pins to the USB peripheral. The GPIO output
  // configuration drives the pin low.
  configure_pin(pa12, push_pull_gpio_output);
  hal::sleep_for(10ms);
  configure_pin(pa11, push_pull_alternative_output);
  configure_pin(pa12, push_pull_alternative_output);
  power_on(peripheral::usb);
  // Start from the reset state, whatever ran before (e.g. a bootloader) left.
  reset_peripheral(peripheral::usb);

  // RM0008 section 23.4.2: leave power down, wait for the analog part to start
  // (tSTARTUP, 1 us), then leave reset.
  usb_reg->cntr = control::force_reset.value<u32>();
  hal::sleep_for(1ms);
  usb_reg->cntr = 0;
  usb_reg->istr = 0;

  usb_reg->btable = 0;
  descriptor(0).transmit_address = buffer_table_size;
  descriptor(0).receive_address = buffer_table_size + control_packet_size;
  m_types[0] = value(endpoint_type::control);
  m_packet_sizes[0] = control_packet_size;
  handle_bus_reset();

  s_usb = this;
  cortex_m::enable_interrupt(irq::usb_lp_can1_rx0, &interrupt_handler);
  // The high priority interrupt is only for isochronous and double-buffered
  // bulk endpoints, which this driver doesn't use.
  usb_reg->cntr = bit_value(0U)
                    .set<control::transfer_interrupt>()
                    .set<control::reset_interrupt>()
                    .set<control::suspend_interrupt>()
                    .set<control::wakeup_interrupt>()
                    .get();
}

usb::~usb()
{
  usb_reg->cntr =
    bit_value(0U).set<control::force_reset>().set<control::power_down>().get();
  cortex_m::disable_interrupt(irq::usb_lp_can1_rx0);
  s_usb = nullptr;
  power_off(peripheral::usb);

  reset_pin(pa11);
  reset_pin(pa12);
  release_pin(pa11);
  release_pin(pa12);
  release(peripheral::can1);
  release(peripheral::usb);
}

void usb::interrupt_handler()
{
  using reg = endpoint_register;
  auto& self = *s_usb;
  auto const status = usb_reg->istr;

  // Each status flag clears on a 0 and ignores a 1
  if (bit_is_set<interrupt_status::reset>(status)) {
    usb_reg->istr = ~interrupt_status::reset.value<u32>();
    self.handle_bus_reset();
    notify_bus_event(self.m_bus_event_callback, hal::usb::bus_event::reset);
  }

  if (bit_is_set<interrupt_status::suspend>(status)) {
    bit_modify(usb_reg->cntr).set<control::force_suspend>();
    usb_reg->istr = ~interrupt_status::suspend.value<u32>();
    notify_bus_event(self.m_bus_event_callback, hal::usb::bus_event::suspend);
  }

  if (bit_is_set<interrupt_status::wakeup>(status)) {
    bit_modify(usb_reg->cntr).clear<control::force_suspend>();
    usb_reg->istr = ~interrupt_status::wakeup.value<u32>();
    notify_bus_event(self.m_bus_event_callback, hal::usb::bus_event::resume);
  }

  // ISTR's transfer flag stays set while any endpoint has a completed
  // transfer, and its ID field names one of them.
  while (bit_is_set<interrupt_status::transfer>(usb_reg->istr)) {
    auto const endpoint = static_cast<u8>(
      bit_extract<interrupt_status::endpoint_id>(usb_reg->istr));
    auto const epr = usb_reg->epr[endpoint];

    if (bit_is_set<reg::transmit_complete>(epr)) {
      clear_flag<reg::transmit_complete>(endpoint);
      self.m_transmit_notifiers[endpoint].notify();
    }

    if (bit_is_set<reg::receive_complete>(epr)) {
      clear_flag<reg::receive_complete>(endpoint);
      if (endpoint == 0) {
        notify_bus_event(self.m_bus_event_callback,
                         bit_is_set<reg::setup>(epr)
                           ? hal::usb::bus_event::setup_packet
                           : hal::usb::bus_event::data_packet);
      } else if (auto* const callback = self.m_receive_callbacks[endpoint]) {
        callback->callback();
      }
    }
  }
}

void usb::handle_bus_reset() noexcept
{
  // A bus reset leaves the device at address 0 with every endpoint disabled
  // (RM0008 section 23.4.2). Set the claimed ones up again.
  usb_reg->daddr = enable_function.value<u32>();
  for (u8 endpoint = 0; endpoint < endpoint_count; endpoint++) {
    if (m_packet_sizes[endpoint] != 0) {
      configure_endpoint(endpoint);
    }
  }
}

void usb::configure_endpoint(u8 p_endpoint) noexcept
{
  using reg = endpoint_register;
  descriptor(p_endpoint).receive_count =
    receive_size_field(m_packet_sizes[p_endpoint]);
  // Every toggle and flag bit written as 0 except the flags, which a 1 keeps
  usb_reg->epr[p_endpoint] = bit_value(0U)
                               .insert<reg::address>(p_endpoint)
                               .insert<reg::type>(m_types[p_endpoint])
                               .set<reg::transmit_complete>()
                               .set<reg::receive_complete>()
                               .get();
  reset_transmit(p_endpoint);
  reset_receive(p_endpoint);
  m_bytes_read[p_endpoint] = 0;
}

u8 usb::claim_endpoint(u8 p_type, packet_size p_size)
{
  u32 const size = value(p_size);
  u8 number = 0;
  for (u8 endpoint = 1; endpoint < endpoint_count; endpoint++) {
    if (m_packet_sizes[endpoint] == 0) {
      number = endpoint;
      break;
    }
  }
  if (number == 0) {
    throw hal::device_or_resource_busy(this);
  }

  // First fit: try the start of pair memory and the end of each claimed pair's
  // memory, and take the lowest that fits.
  auto const fits = [this, size](u32 p_start) {
    if ((p_start + (2U * size)) > packet_memory_size) {
      return false;
    }
    for (u8 endpoint = 1; endpoint < endpoint_count; endpoint++) {
      if (m_packet_sizes[endpoint] == 0) {
        continue;
      }
      u32 const begin = descriptor(endpoint).transmit_address;
      u32 const end = begin + (2U * m_packet_sizes[endpoint]);
      if ((p_start < end) and (begin < (p_start + (2U * size)))) {
        return false;
      }
    }
    return true;
  };
  u32 start = packet_memory_size;
  if (fits(first_pair_address)) {
    start = first_pair_address;
  }
  for (u8 endpoint = 1; endpoint < endpoint_count; endpoint++) {
    if (m_packet_sizes[endpoint] == 0) {
      continue;
    }
    u32 const end =
      descriptor(endpoint).transmit_address + (2U * m_packet_sizes[endpoint]);
    if ((end < start) and fits(end)) {
      start = end;
    }
  }
  if (start == packet_memory_size) {
    throw hal::device_or_resource_busy(this);
  }

  descriptor(number).transmit_address = start;
  descriptor(number).receive_address = start + size;
  m_types[number] = p_type;
  // A non-zero size marks the number as claimed, so it is set last
  m_packet_sizes[number] = static_cast<u8>(size);
  configure_endpoint(number);
  return number;
}

void usb::release_endpoint(u8 p_endpoint) noexcept
{
  using reg = endpoint_register;
  auto const epr = usb_reg->epr[p_endpoint];
  write_endpoint(
    usb_reg->epr[p_endpoint],
    status_toggle<reg::transmit_status>(epr, endpoint_status::disabled) |
      status_toggle<reg::receive_status>(epr, endpoint_status::disabled));
  m_receive_callbacks[p_endpoint] = nullptr;
  m_packet_sizes[p_endpoint] = 0;
}

void usb::write(u8 p_endpoint,
                mem::scatter_span<byte const> p_data,
                time_duration p_time_limit)
{
  auto& entry = descriptor(p_endpoint);
  auto* const memory = packet_memory(entry.transmit_address);
  u32 const size = m_packet_sizes[p_endpoint];
  u32 count = entry.transmit_count;
  // Bytes an earlier write left in packet memory go out before this write's
  u32 const carried = count;
  u32 sent = 0;

  for (auto const chunk : p_data.spans()) {
    for (auto const data : chunk) {
      if (count == size) {
        entry.transmit_count = count;
        if (not transmit(p_endpoint, p_time_limit)) {
          throw hal::timed_out(this, (sent > carried) ? (sent - carried) : 0U);
        }
        sent += count;
        count = 0;
      }
      auto& word = memory[count / 2U];
      if ((count & 1U) == 0) {
        word = data;
      } else {
        word = (word & 0xFFU) | (static_cast<u32>(data) << 8U);
      }
      count++;
    }
  }
  entry.transmit_count = count;

  // Send a full packet now, so that writing nothing next sends the zero length
  // packet that ends the transfer. The control endpoint keeps it until then:
  // the host may have asked for exactly this much data, and it never takes a
  // zero length packet after that.
  constexpr u8 control_endpoint_number = 0;
  if ((p_endpoint != control_endpoint_number) and (count == size)) {
    if (not transmit(p_endpoint, p_time_limit)) {
      throw hal::timed_out(this, (sent > carried) ? (sent - carried) : 0U);
    }
  }

  if ((p_data.length() == 0) and not transmit(p_endpoint, p_time_limit)) {
    throw hal::timed_out(this);
  }
}

bool usb::transmit(u8 p_endpoint, time_duration p_time_limit)
{
  using namespace std::chrono_literals;
  using reg = endpoint_register;

  // Without remote wakeup, the packet waits for the host to resume the bus
  if (m_remote_wakeup and bit_is_set<control::force_suspend>(usb_reg->cntr)) {
    // RM0008 section 23.4.5: signal resume for 1 to 15 ms to wake the host
    bit_modify(usb_reg->cntr)
      .clear<control::force_suspend>()
      .set<control::resume_request>();
    hal::sleep_for(2ms);
    bit_modify(usb_reg->cntr).clear<control::resume_request>();
  }

  // The transfer interrupt stays enabled, so there is nothing to disarm
  hal::notifier::scope operation(m_transmit_notifiers[p_endpoint],
                                 []() noexcept {});
  // The hardware moves the status from VALID to NAK once the host has the
  // packet
  set_status<reg::transmit_status>(p_endpoint, endpoint_status::valid);
  while (has_status<reg::transmit_status>(p_endpoint, endpoint_status::valid)) {
    if (not operation.block_for(p_time_limit) and
        has_status<reg::transmit_status>(p_endpoint, endpoint_status::valid)) {
      set_status<reg::transmit_status>(p_endpoint, endpoint_status::nak);
      descriptor(p_endpoint).transmit_count = 0;
      return false;
    }
  }
  descriptor(p_endpoint).transmit_count = 0;
  return true;
}

usize usb::read(u8 p_endpoint, mem::scatter_span<byte> p_buffer)
{
  using reg = endpoint_register;
  // The hardware moves the status from VALID to NAK when a packet arrives
  if (not has_status<reg::receive_status>(p_endpoint, endpoint_status::nak)) {
    return 0;
  }

  auto const& entry = descriptor(p_endpoint);
  u32 const received = entry.receive_count & received_count_mask;
  auto const* const memory = packet_memory(entry.receive_address);
  u32 offset = m_bytes_read[p_endpoint];
  usize total = 0;

  for (auto const chunk : p_buffer.spans()) {
    auto const count = std::min<usize>(chunk.size(), received - offset);
    for (usize index = 0; index < count; index++) {
      auto const word = memory[offset / 2U];
      chunk[index] = static_cast<byte>(word >> ((offset & 1U) * 8U));
      offset++;
    }
    total += count;
  }

  if (offset == received) {
    // The whole packet is read, so the endpoint can take the next one
    offset = 0;
    set_status<reg::receive_status>(p_endpoint, endpoint_status::valid);
  }
  m_bytes_read[p_endpoint] = static_cast<u8>(offset);
  return total;
}

hal::usb::endpoint_info usb::driver_info() const
{
  return {
    .size = control_packet_size,
    .number = 0,
    .stalled =
      has_status<endpoint_register::transmit_status>(0, endpoint_status::stall),
  };
}

void usb::driver_stall(bool p_should_stall)
{
  using reg = endpoint_register;
  if (p_should_stall) {
    set_status<reg::receive_status>(0, endpoint_status::stall);
    set_status<reg::transmit_status>(0, endpoint_status::stall);
  } else {
    set_status<reg::receive_status>(0, endpoint_status::valid);
    set_status<reg::transmit_status>(0, endpoint_status::nak);
  }
}

void usb::driver_reset()
{
  configure_endpoint(0);
}

void usb::driver_connect(bool p_should_connect)
{
  bit_modify(usb_reg->daddr).insert<enable_function>(p_should_connect);
}

void usb::driver_set_address(u8 p_address)
{
  usb_reg->daddr = enable_function.value<u32>() | (p_address & 0x7FU);
}

void usb::driver_write(mem::scatter_span<byte const> p_data,
                       time_duration p_time_limit)
{
  using reg = endpoint_register;
  // Stall the host's status packet until the data stage is over
  set_status<reg::receive_status>(0, endpoint_status::stall);
  set_status<reg::transmit_status>(0, endpoint_status::nak);
  write(0, p_data, p_time_limit);
  if (p_data.length() == 0) {
    // The last packet has gone out. Stall further IN requests and take the
    // host's status packet.
    set_status<reg::transmit_status>(0, endpoint_status::stall);
    set_status<reg::receive_status>(0, endpoint_status::valid);
  }
}

usize usb::driver_read(mem::scatter_span<byte> p_buffer)
{
  return read(0, p_buffer);
}

void usb::driver_on_bus_event(hal::usb::bus_event_callback& p_callback)
{
  if (m_bus_event_callback != nullptr) {
    throw hal::subscription_busy(this);
  }
  m_bus_event_callback = &p_callback;
}

void usb::driver_clear_bus_event() noexcept
{
  m_bus_event_callback = nullptr;
}

void usb::driver_remote_wakeup_enable(bool p_enabled)
{
  m_remote_wakeup = p_enabled;
}

bool usb::driver_remote_wakeup_granted()
{
  return m_remote_wakeup;
}

void usb::driver_acknowledge_sleep(bool)
{
  // The peripheral has no link power management (LPM) sleep state
}

hal::usb::lpm_support usb::driver_supports_lpm()
{
  return hal::usb::lpm_support().remote_wakeup_supported(true);
}

template<class In, class Out>
usb::endpoints<In, Out>::endpoints(hal::ref<usb> p_usb,
                                   packet_size p_packet_size)
  : in(*this)
  , out(*this)
  , m_usb(p_usb)
  , m_number(p_usb->claim_endpoint(
      value(std::is_base_of_v<hal::usb::bulk_in_endpoint, In>
              ? endpoint_type::bulk
              : endpoint_type::interrupt),
      p_packet_size))
{
}

template<class In, class Out>
usb::endpoints<In, Out>::endpoints::~endpoints()
{
  m_usb->release_endpoint(m_number);
}

template<class In, class Out>
usb::endpoints<In, Out>::in_endpoint::in_endpoint(endpoints& p_pair)
  : m_pair(&p_pair)
{
}

template<class In, class Out>
hal::usb::endpoint_info usb::endpoints<In, Out>::in_endpoint::driver_info()
  const
{
  auto const number = m_pair->m_number;
  return {
    .size = m_pair->m_usb->m_packet_sizes[number],
    .number = static_cast<u8>(number | 0x80U),
    .stalled = has_status<endpoint_register::transmit_status>(
      number, endpoint_status::stall),
  };
}

template<class In, class Out>
void usb::endpoints<In, Out>::in_endpoint::driver_stall(bool p_should_stall)
{
  set_status<endpoint_register::transmit_status>(
    m_pair->m_number,
    p_should_stall ? endpoint_status::stall : endpoint_status::nak);
}

template<class In, class Out>
void usb::endpoints<In, Out>::in_endpoint::driver_reset()
{
  reset_transmit(m_pair->m_number);
}

template<class In, class Out>
void usb::endpoints<In, Out>::in_endpoint::driver_write(
  mem::scatter_span<byte const> p_data,
  time_duration p_time_limit)
{
  m_pair->m_usb->write(m_pair->m_number, p_data, p_time_limit);
}

template<class In, class Out>
usb::endpoints<In, Out>::out_endpoint::out_endpoint(endpoints& p_pair)
  : m_pair(&p_pair)
{
}

template<class In, class Out>
hal::usb::endpoint_info usb::endpoints<In, Out>::out_endpoint::driver_info()
  const
{
  auto const number = m_pair->m_number;
  return {
    .size = m_pair->m_usb->m_packet_sizes[number],
    .number = number,
    .stalled = has_status<endpoint_register::receive_status>(
      number, endpoint_status::stall),
  };
}

template<class In, class Out>
void usb::endpoints<In, Out>::out_endpoint::driver_stall(bool p_should_stall)
{
  set_status<endpoint_register::receive_status>(
    m_pair->m_number,
    p_should_stall ? endpoint_status::stall : endpoint_status::valid);
}

template<class In, class Out>
void usb::endpoints<In, Out>::out_endpoint::driver_reset()
{
  reset_receive(m_pair->m_number);
  m_pair->m_usb->m_bytes_read[m_pair->m_number] = 0;
}

template<class In, class Out>
void usb::endpoints<In, Out>::out_endpoint::driver_on_receive(
  hal::usb::receive_callback& p_callback)
{
  auto& slot = m_pair->m_usb->m_receive_callbacks[m_pair->m_number];
  if (slot != nullptr) {
    throw hal::subscription_busy(this);
  }
  slot = &p_callback;
}

template<class In, class Out>
void usb::endpoints<In, Out>::out_endpoint::driver_clear_receive() noexcept
{
  m_pair->m_usb->m_receive_callbacks[m_pair->m_number] = nullptr;
}

template<class In, class Out>
usize usb::endpoints<In, Out>::out_endpoint::driver_read(
  mem::scatter_span<byte> p_buffer)
{
  return m_pair->m_usb->read(m_pair->m_number, p_buffer);
}

template class usb::endpoints<hal::usb::bulk_in_endpoint,
                              hal::usb::bulk_out_endpoint>;
template class usb::endpoints<hal::usb::interrupt_in_endpoint,
                              hal::usb::interrupt_out_endpoint>;
}  // namespace hal::stm32f1::inline v2
