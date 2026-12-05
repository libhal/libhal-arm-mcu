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

module arm_mcu_demos;

import std;

import hal;
import hal.util;
import hal.usb;

namespace {
struct line_coding_packet
{
  [[maybe_unused]] constexpr static hal::usize baud_rate_offset = 0;
  constexpr static hal::usize stop_bits_offset = 4;
  constexpr static hal::usize parity_offset = 5;
  constexpr static hal::usize data_bits_offset = 6;

  enum class stop_bits_e : hal::u8
  {
    one = 0,
    one_and_half = 1,
    two = 2,
  };

  enum class parity_e : hal::u8
  {
    none = 0,
    odd = 1,
    even = 2,
    mark = 3,
    space = 4,
  };

  constexpr line_coding_packet() = default;

  [[nodiscard]] constexpr hal::u32 baud_rate() const
  {
    return static_cast<hal::u32>(raw_bytes[0]) |
           static_cast<hal::u32>(raw_bytes[1]) << 8 |
           static_cast<hal::u32>(raw_bytes[2]) << 16 |
           static_cast<hal::u32>(raw_bytes[3]) << 24;
  }

  [[nodiscard]] constexpr stop_bits_e stop_bits() const
  {
    return static_cast<enum stop_bits_e>(raw_bytes[stop_bits_offset]);
  }

  [[nodiscard]] constexpr parity_e parity() const
  {
    return static_cast<parity_e>(raw_bytes[parity_offset]);
  }

  [[nodiscard]] constexpr hal::u8 data_bits() const
  {
    return raw_bytes[data_bits_offset];
  }

  constexpr bool operator==(line_coding_packet const& p_rhs) const = default;

  std::array<hal::u8, 7> raw_bytes{};
};

struct control_line_state
{
  static constexpr auto dtr_mask = hal::bit_mask::from<0>();
  static constexpr auto rts_mask = hal::bit_mask::from<1>();

  constexpr control_line_state() = default;

  [[nodiscard]] constexpr bool dtr() const
  {
    return hal::bit_extract<dtr_mask>(raw);
  }

  [[nodiscard]] constexpr bool rts() const
  {
    return hal::bit_extract<rts_mask>(raw);
  }

  constexpr bool operator==(control_line_state const&) const = default;

  hal::u16 raw = 0;
};

/**
 * @brief USB CDC-ACM virtual serial port interface.
 *
 * The application polls `read()`. Data from the host means the port is open.
 *
 * `is_enumerated()` tracks the `host_event::enumerated`/`host_event::reset`
 * events that the enumerator reports to every interface through
 * `handle_host_event()`.
 */
class usb_cdc_serial : public hal::usb::interface
{
public:
  usb_cdc_serial(hal::ref<hal::steady_clock> p_clock,
                 hal::ref<hal::usb::bulk_out_endpoint> p_serial_rx,
                 hal::ref<hal::usb::bulk_in_endpoint> p_serial_tx,
                 hal::ref<hal::usb::interrupt_in_endpoint> p_status_in)
    : m_clock(p_clock)
    , m_serial_rx(p_serial_rx)
    , m_serial_tx(p_serial_tx)
    , m_status_in(p_status_in)
  {
  }

  void write(mem::scatter_span<hal::byte const> p_data)
  {
    // The host only takes data while a terminal has the port open, which it
    // signals with DTR. Writing otherwise would wait and time out.
    if (not m_port_connected or not m_control_line_state.dtr()) {
      return;
    }
    // At full speed the host asks for bulk data about every millisecond while
    // it reads the port
    constexpr auto time_limit = std::chrono::milliseconds(10);
    try {
      hal::usb::write_and_flush(*m_serial_tx, p_data, time_limit);
    } catch (hal::timed_out const&) {
      // The host stopped reading, or suspended the bus. Treat the port as
      // closed until the host sends data again.
      m_port_connected = false;
    }
  }

  hal::usize read(mem::scatter_span<hal::byte> p_buffer)
  {
    auto const length = m_serial_rx->read(p_buffer);
    if (length != 0) {
      m_port_connected = true;
    }
    return length;
  }

  [[nodiscard]] bool port_connected() const
  {
    return m_port_connected;
  }

  [[nodiscard]] bool is_enumerated() const
  {
    return m_enumerated;
  }

  [[nodiscard]] control_line_state get_control_line_state() const
  {
    return m_control_line_state;
  }

  [[nodiscard]] line_coding_packet get_line_coding() const
  {
    return m_line_coding;
  }

private:
  hal::usb::interface::descriptor_count driver_write_descriptors(
    hal::usb::interface::descriptor_start p_start,
    hal::usb::endpoint_io& p_endpoint) override
  {
    // As required by the rules of "descriptor_start", the interface and
    // string numbers should be checked and if they are set, then those
    // values must be stored so they are used later by the enumerator.
    if (p_start.interface.has_value()) {
      m_start.interface = p_start.interface;
    }
    if (p_start.string.has_value()) {
      m_start.string = p_start.string;
    }

    auto const start = m_start.interface.value_or(0);
    auto const idx1 = static_cast<hal::u8>(start + 0);
    auto const idx2 = static_cast<hal::u8>(start + 1);
    auto const cdc = std::to_underlying(hal::usb::class_code::cdc_control);

    auto const interface_association_descriptor = std::to_array<hal::byte>({
      // Interface Association Descriptor
      0x08,  // bLength
      0x0B,  // bDescriptorType (Interface Association)
      idx1,  // bFirstInterface
      0x02,  // bInterfaceCount
      cdc,   // bFunctionClass (Communications Device Class)
      0x02,  // bFunctionSubClass (Abstract Control Model)
      0x01,  // bFunctionProtocol (AT Commands V.250)
      0x00,  // iFunction
    });

    auto const control_interface = hal::usb::generate_interface_descriptor({
      .interface_number = idx1,
      .alternate_setting = 0x00,
      .num_endpoints = 1,
      .interface_class = hal::usb::class_code::cdc_control,
      .interface_subclass = 0x02,      // Abstract Control Model
      .interface_protocol = 0x01,      // AT Commands V.250
      .interface_string_index = 0x00,  // No string associated with this
    });

    auto const cdc_header = std::to_array<hal::byte>({
      // CDC Header Functional Descriptor
      0x05,  // bLength
      0x24,  // bDescriptorType (CS_INTERFACE)
      0x00,  // bDescriptorSubtype (Header)
      0x10,  // bcdCDC (1.10) part 1
      0x01,  // bcdCDC (1.10) part 2

      // CDC ACM Functional Descriptor
      0x04,  // bLength
      0x24,  // bDescriptorType (CS_INTERFACE)
      0x02,  // bDescriptorSubtype (Abstract Control Management)
      0x02,  // bmCapabilities
    });

    auto const cdc_footer = std::to_array<hal::byte>({
      // CDC Union Functional Descriptor
      0x05,  // bLength
      0x24,  // bDescriptorType (CS_INTERFACE)
      0x06,  // bDescriptorSubtype (Union)
      idx1,  // bControlInterface
      idx2,  // bSubordinateInterface0

      // CDC Call Management Functional Descriptor
      0x05,  // bLength
      0x24,  // bDescriptorType (CS_INTERFACE)
      0x01,  // bDescriptorSubtype (Call Management)
      0x00,  // bmCapabilities
      idx2,  // bDataInterface
    });

    auto const status_ep_descriptor =
      hal::usb::generate_endpoint_descriptor(*m_status_in, 0xff);

    auto const data_interface = hal::usb::generate_interface_descriptor({
      .interface_number = idx2,
      .alternate_setting = 0x00,
      .num_endpoints = 2,
      .interface_class = hal::usb::class_code::cdc_data,
      .interface_subclass = 0x00,      // nothing
      .interface_protocol = 0x00,      // nothing
      .interface_string_index = 0x00,  // no strings
    });

    auto const data_rx_descriptor =
      hal::usb::generate_endpoint_descriptor(*m_serial_rx, 0);
    auto const data_tx_descriptor =
      hal::usb::generate_endpoint_descriptor(*m_serial_tx, 0);

    mem::scatter_array<hal::byte const, 8> descriptor(
      interface_association_descriptor,
      control_interface,
      cdc_header,
      cdc_footer,
      status_ep_descriptor,
      data_interface,
      data_rx_descriptor,
      data_tx_descriptor);

    std::ignore = p_endpoint.write(descriptor);

    // Report back to the enumerator that we have 2 interfaces available.
    return hal::usb::interface::descriptor_count{ .interface = 2, .string = 0 };
  }

  bool driver_write_string_descriptor(hal::u8, hal::usb::endpoint_io&) override
  {
    // This interface has NO string descriptors so this API always returns
    // false.
    return false;
  }

  bool driver_handle_request(hal::usb::setup_packet const& p_setup,
                             hal::usb::endpoint_io& p_endpoint) override
  {
    // CDC Class-Specific Request Codes
    constexpr hal::u8 cdc_set_line_coding = 0x20;
    constexpr hal::u8 cdc_get_line_coding = 0x21;
    constexpr hal::u8 cdc_set_control_line_state = 0x22;
    constexpr hal::u8 cdc_send_break = 0x23;
    constexpr hal::u8 clear_feature = 0x01;

    // To get a request from the host means that we can assume we are
    // connected.
    m_port_connected = true;

    switch (p_setup.request()) {
      case clear_feature: {
        auto const ep_addr = static_cast<hal::u8>(p_setup.index());
        if (ep_addr == m_serial_rx->info().number) {
          m_serial_rx->reset();
        } else if (ep_addr == m_serial_tx->info().number) {
          m_serial_tx->reset();
        } else if (ep_addr == m_status_in->info().number) {
          m_status_in->reset();
        } else {
          return false;  // Unknown endpoint
        }
        return true;
      }

      case cdc_get_line_coding: {
        std::ignore = p_endpoint.write(mem::scatter_span<hal::byte const>{
          std::span(m_line_coding.raw_bytes) });
        return true;
      }

      case cdc_set_line_coding: {
        // It takes time for the HOST to send additional data packets after
        // the setup, so use a deadline of 1ms of time to retrieve the 7
        // bytes needed for the line coding.
        using namespace std::chrono_literals;

        auto const deadline = hal::future_deadline(*m_clock, 1ms);
        auto bytes_read = 0uz;
        while (deadline > m_clock->uptime()) {
          auto const sub_buffer =
            std::span(m_line_coding.raw_bytes).subspan(bytes_read);

          bytes_read +=
            p_endpoint.read(mem::scatter_span<hal::byte>{ sub_buffer });

          if (bytes_read >= m_line_coding.raw_bytes.size()) {
            return true;
          }
        }
        return false;
      }

      case cdc_set_control_line_state: {
        m_control_line_state.raw = p_setup.value();
        return true;
      }

      case cdc_send_break: {
        // SEND BREAK (do nothing currently)
        return true;
      }

      default:
        return false;
    }
  }

  void driver_handle_host_event(hal::usb::host_event p_event) override
  {
    switch (p_event) {
      case hal::usb::host_event::reset:
        m_port_connected = false;
        m_enumerated = false;
        m_serial_rx->reset();
        m_serial_tx->reset();
        m_status_in->reset();
        break;
      case hal::usb::host_event::enumerated:
        m_port_connected = true;
        m_enumerated = true;
        m_serial_rx->reset();
        m_serial_tx->reset();
        m_status_in->reset();
        break;
      case hal::usb::host_event::suspend_with_wakeup:
        break;
      case hal::usb::host_event::suspend_without_wakeup:
        m_port_connected = false;
        break;
      case hal::usb::host_event::resume:
        m_port_connected = true;
        break;
      default:  // The rest...
        break;
    }
  }

  hal::ref<hal::steady_clock> m_clock;
  hal::ref<hal::usb::bulk_out_endpoint> m_serial_rx;
  hal::ref<hal::usb::bulk_in_endpoint> m_serial_tx;
  hal::ref<hal::usb::interrupt_in_endpoint> m_status_in;
  line_coding_packet m_line_coding{};
  hal::usb::interface::descriptor_start m_start{};
  control_line_state m_control_line_state{};
  bool m_port_connected = false;
  bool m_enumerated = false;
};
}  // namespace

void application()
{
  using namespace std::literals;
  using namespace std::chrono_literals;

  auto clock = resources::clock();
  auto console = resources::console();

  usb_cdc_serial serial(clock,
                        resources::usb_bulk_out_endpoint(),
                        resources::usb_bulk_in_endpoint(),
                        resources::usb_interrupt_in_endpoint());

  hal::usb::inplace_enumerator usb_enumerator(
    resources::usb_control_endpoint(),
    {
      .manufacturer = u"libhal",
      .product = u"libhal virtual serial",
      .serial_number = u"0001",
      // pid.codes test IDs, for development only
      .vendor_id = 0x1209,
      .product_id = 0x0001,
      // Takes default for everything else
    },
    serial);

  hal::write(*console, R"(
Starting USB CDC virtual serial port application...

This demo does the following:

- Sends 'Hello, World' every 4 seconds while a terminal has the port open
- Echoes received data
- Logs if DTR or RTS have changed state
- Prints '-' on USB RESET
- Prints '+' if enumeration was completed

)");

  auto const send_period = 4s;
  auto send_deadline = hal::future_deadline(*clock, send_period);

  auto const activity_period = 250ms;
  auto dot_deadline = hal::future_deadline(*clock, activity_period);

  auto last_control_line_state = serial.get_control_line_state();
  auto last_line_coding = serial.get_line_coding();
  bool previously_enumerated = false;

  while (true) {
    usb_enumerator.poll();

    bool exception_caught = false;
    int error_code_to_print = 0;
    try {
      std::array<char, 16> buffer{};
      auto const length = serial.read(
        mem::scatter_span<hal::byte>{ hal::as_writable_bytes(buffer) });

      if (length != 0) {
        hal::print<128>(
          *console, "\n[Received]:(%.*s)\n", length, buffer.data());
      }

      // Control-line state and line coding are reported through one
      // shared print<> instantiation instead of three separate ones (was:
      // print<32, bool> for DTR, print<32, bool> for RTS, print<128, u32,
      // int, int, int> for line coding) -- each distinct print<N, ...>
      // signature compiles to its own function, so collapsing them onto
      // one signature removes duplicate generated code. A full fix (an
      // inlined-buffer print that takes a span instead of a template
      // buffer_size) is future work.
      bool line_state_changed = false;

      if (auto const current_control_line_state =
            serial.get_control_line_state();
          current_control_line_state != last_control_line_state) {
        last_control_line_state = current_control_line_state;
        line_state_changed = true;
      }

      if (auto const current_line_coding = serial.get_line_coding();
          current_line_coding != last_line_coding) {
        last_line_coding = current_line_coding;
        line_state_changed = true;
      }

      if (line_state_changed) {
        hal::print<128>(
          *console,
          "\n[LINE STATE]:(dtr=%d, rts=%d, baud=%lu, stop=%d, parity=%d, "
          "data_bits=%d)\n",
          static_cast<int>(last_control_line_state.dtr()),
          static_cast<int>(last_control_line_state.rts()),
          last_line_coding.baud_rate(),
          static_cast<int>(last_line_coding.stop_bits()),
          static_cast<int>(last_line_coding.parity()),
          static_cast<int>(last_line_coding.data_bits()));
      }

      auto const now = clock->uptime();

      if (serial.is_enumerated()) {
        if (not previously_enumerated) {
          hal::write(*console, "\n[ENUMERATED]\n");
          previously_enumerated = true;
        }
        if (now >= dot_deadline) {
          hal::write(*console, "+");
          dot_deadline = hal::future_deadline(*clock, activity_period);
        }
        if (now >= send_deadline) {
          serial.write(mem::scatter_span<hal::byte const>{
            hal::as_bytes("Hello, World\n"sv) });
          hal::write(*console, "\n[SENT]:(Hello, World\\n)\n");
          send_deadline = hal::future_deadline(*clock, send_period);
        }
      } else {
        if (previously_enumerated) {
          hal::write(*console, "\n[ENUMERATION LOST]\n");
          previously_enumerated = false;
        }
        if (now >= dot_deadline) {
          hal::write(*console, "-");
          dot_deadline = hal::future_deadline(*clock, activity_period);
        }
      }
    } catch (hal::exception const& p_error) {
      exception_caught = true;
      error_code_to_print = static_cast<int>(p_error.error_code());
    }
    if (exception_caught) {
      hal::print<64>(
        *console, "\nException Error Code '%d' caught\n", error_code_to_print);
    }
  }
}
