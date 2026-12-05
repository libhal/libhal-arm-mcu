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

namespace {
// Writes `p_data` to an IN-capable endpoint (control or in_endpoint derived)
// and finishes the transfer with a flush (empty write), matching the
// two-step "fill then flush" contract documented on `hal::usb::in_endpoint::
// write()`. This demo doesn't use libhal-usb, whose write_and_flush() does the
// same.
// The host asks for a control transfer's data right after the request, so a
// control write only waits this long if the host stopped asking
constexpr auto control_time_limit = std::chrono::milliseconds(50);

template<typename Endpoint>
void write_and_flush(Endpoint& p_endpoint, std::span<hal::byte const> p_data)
{
  p_endpoint.write({ p_data }, control_time_limit);
  p_endpoint.write({}, control_time_limit);
}

void write_string_descriptor(hal::usb::control_endpoint& p_control_endpoint,
                             hal::u8 p_descriptor_index,
                             hal::usize p_length,
                             std::span<std::u16string_view const> p_strings)
{
  // Our span of strings is zero indexed; p_descriptor_index is 1-indexed.
  p_descriptor_index -= 1;
  if (p_descriptor_index >= p_strings.size()) {
    throw hal::argument_out_of_domain(&p_control_endpoint);
  }

  auto const str = p_strings[p_descriptor_index];
  auto str_span = std::as_bytes(std::span(str));

  std::array<hal::byte, 2> const header = {
    static_cast<hal::byte>(str_span.size() + 2),
    0x03,
  };

  auto const header_write_length = std::min(header.size(), p_length);
  p_control_endpoint.write({ std::span(header).first(header_write_length) },
                           control_time_limit);
  p_length -= header_write_length;

  auto const string_write_length = std::min(str_span.size(), p_length);
  if (string_write_length > 0) {
    p_control_endpoint.write(
      { std::span<hal::byte const>(
        reinterpret_cast<hal::byte const*>(str_span.data()),
        string_write_length) },
      control_time_limit);
  }

  p_control_endpoint.write({}, control_time_limit);
}
}  // namespace

void application()
{
  using namespace std::chrono_literals;
  using namespace std::string_view_literals;

  auto console = resources::console();

  hal::write(*console, "Starting USB CDC (raw) demo...\n");

  auto control_endpoint = resources::usb_control_endpoint();
  auto serial_data_ep_out = resources::usb_bulk_out_endpoint();
  auto serial_data_ep_in = resources::usb_bulk_in_endpoint();
  auto status_ep_out = resources::usb_interrupt_out_endpoint();
  auto status_ep_in = resources::usb_interrupt_in_endpoint();

  // Device Descriptor (18 bytes)
  std::array<hal::byte, 18> const device_descriptor = {
    0x12,  // bLength (18 bytes)
    0x01,  // bDescriptorType (Device)
    0x00,
    0x02,  // bcdUSB (2.0)
    0x02,  // bDeviceClass (0x02 CDC)
    0x02,  // bDeviceSubClass (0x02 ACM)
    0x00,  // bDeviceProtocol
    static_cast<hal::byte>(control_endpoint->info().size),  // bMaxPacketSize0
    0x09,
    0x12,  // idVendor (0x1209, pid.codes, for development only)
    0x01,
    0x00,  // idProduct (0x0001, pid.codes test ID)
    0x00,
    0x01,  // bcdDevice (1.0)
    0x01,  // iManufacturer (String #1)
    0x02,  // iProduct (String #2)
    0x03,  // iSerialNumber (String #3)
    0x01,  // bNumConfigurations
  };

  std::array<hal::byte, 75> config_descriptor = {
    // Configuration Descriptor
    0x09,  // bLength
    0x02,  // bDescriptorType (Configuration)
    75,
    0x00,  // wTotalLength (75 bytes)
    0x02,  // bNumInterfaces
    0x01,  // bConfigurationValue
    0x00,  // iConfiguration (String Index)
    0x80,  // bmAttributes (Bus Powered)
    0x32,  // bMaxPower (100mA)

    // Interface Association Descriptor
    0x08,  // bLength
    0x0B,  // bDescriptorType (Interface Association)
    0x00,  // bFirstInterface
    0x02,  // bInterfaceCount
    0x02,  // bFunctionClass (CDC)
    0x02,  // bFunctionSubClass (Abstract Control Model)
    0x01,  // bFunctionProtocol
    0x00,  // iFunction (String Index)

    // Interface Descriptor (Control)
    0x09,  // bLength
    0x04,  // bDescriptorType (Interface)
    0x00,  // bInterfaceNumber
    0x00,  // bAlternateSetting
    0x01,  // bNumEndpoints
    0x02,  // bInterfaceClass (CDC)
    0x02,  // bInterfaceSubClass (Abstract Control Model)
    0x01,  // bInterfaceProtocol (AT Commands V.250)
    0x00,  // iInterface (String Index)

    // CDC Header Functional Descriptor
    0x05,
    0x24,
    0x00,
    0x10,
    0x01,  // bcdCDC (1.10)

    // CDC ACM Functional Descriptor
    0x04,
    0x24,
    0x02,
    0x02,  // bmCapabilities

    // CDC Union Functional Descriptor
    0x05,
    0x24,
    0x06,
    0x00,
    0x01,

    // CDC Call Management Functional Descriptor
    0x05,
    0x24,
    0x01,
    0x00,
    0x01,

    // Endpoint Descriptor (Control IN)
    0x07,  // bLength
    0x05,  // bDescriptorType
    static_cast<hal::byte>(status_ep_in->info().number),
    0x03,  // bmAttributes (Interrupt)
    static_cast<hal::byte>(status_ep_in->info().size),
    0x00,
    0x10,  // bInterval (16 ms)

    // Interface Descriptor (Data)
    0x09,
    0x04,
    0x01,
    0x00,
    0x02,
    0x0A,
    0x00,
    0x00,
    0x00,

    // Endpoint Descriptor (Data OUT)
    0x07,
    0x05,
    static_cast<hal::byte>(serial_data_ep_out->info().number),
    0x02,  // bmAttributes (Bulk)
    static_cast<hal::byte>(serial_data_ep_out->info().size),
    0x00,
    0x00,

    // Endpoint Descriptor (Data IN)
    0x07,
    0x05,
    static_cast<hal::byte>(serial_data_ep_in->info().number),
    0x02,
    static_cast<hal::byte>(serial_data_ep_in->info().size),
    0x00,
    0x00,
  };

  // String Descriptor 0 (Language ID)
  std::array<hal::byte, 4> const lang_descriptor{
    0x04,  // bLength
    0x03,  // bDescriptorType (String)
    0x09,  // wLANGID[0] (0x0409: English-US)
    0x04,
  };

  constexpr auto manufacturer_str = u"libhal inc"sv;
  constexpr auto product_name_str = u"libhal USB device"sv;
  constexpr auto serial_str = u"ab01"sv;
  std::array<std::u16string_view, 3> const strings = {
    manufacturer_str,
    product_name_str,
    serial_str,
  };

  // CDC Class-Specific Request Codes
  constexpr hal::u8 cdc_set_line_coding = 0x20;
  constexpr hal::u8 cdc_get_line_coding = 0x21;
  constexpr hal::u8 cdc_set_control_line_state = 0x22;
  constexpr hal::u8 cdc_send_break = 0x23;

  // Line Coding Structure (7 bytes): 38400 baud, 1 stop bit, no parity, 8
  // data bits.
  std::array<hal::byte, 7> line_coding = {
    0x00, 0x96, 0x00, 0x00, 0x00, 0x00, 0x08,
  };

  hal::u8 configuration = 0;
  hal::usize command_count = 0;

  control_endpoint->connect(true);
  hal::write(*console, "USB connected, awaiting host...\n");

  while (true) {
    // Echo any bulk OUT data received from the host straight to the console.
    std::array<hal::byte, 16> bulk_buffer{};
    auto bulk_bytes = serial_data_ep_out->read({ bulk_buffer });
    while (bulk_bytes != 0) {
      hal::write(*console, { std::span(bulk_buffer).first(bulk_bytes) });
      bulk_bytes = serial_data_ep_out->read({ bulk_buffer });
    }

    // Poll the control endpoint for a new SETUP or DATA packet. This driver
    // supports real setup-packet detection via `on_bus_event()`, but this
    // demo intentionally uses the documented fallback of treating every
    // non-empty read as a command, to keep the loop's structure simple and
    // keep servicing the bulk endpoint above on every pass.
    std::array<hal::byte, 8> rx_buffer{};
    auto const bytes_read = control_endpoint->read({ rx_buffer });
    if (bytes_read == 0) {
      continue;
    }

    auto const buffer = std::span(rx_buffer).first(bytes_read);
    hal::u8 const bm_request_type = buffer[0];
    hal::u8 const b_request = buffer[1];
    hal::u16 const w_value =
      static_cast<hal::u16>((buffer[3] << 8) | buffer[2]);
    hal::u16 const w_index =
      static_cast<hal::u16>((buffer[5] << 8) | buffer[4]);
    hal::u16 const w_length =
      static_cast<hal::u16>((buffer[7] << 8) | buffer[6]);

    if (bm_request_type == 0x00 && b_request == 0x05) {
      // SET_ADDRESS
      control_endpoint->write({}, control_time_limit);
      control_endpoint->set_address(buffer[2]);
      hal::print<32>(*console, "ZLP+SET_ADDR[%d]\n", buffer[2]);
    } else if (bm_request_type == 0x00 && b_request == 0x09) {
      // SET_CONFIGURATION
      configuration = buffer[2];
      serial_data_ep_out->reset();
      status_ep_out->reset();
      control_endpoint->write({}, control_time_limit);
      hal::print<16>(*console, "SET_CONFIG[%u]\n", configuration);
    } else if (bm_request_type == 0x80) {  // Device-to-host
      if (b_request == 0x06) {             // GET_DESCRIPTOR
        hal::u8 const descriptor_index = buffer[2];
        hal::u8 const descriptor_type = buffer[3];
        switch (descriptor_type) {
          case 0x01:  // Device Descriptor
            write_and_flush(*control_endpoint,
                            std::span(device_descriptor).first(w_length));
            break;
          case 0x02:  // Configuration Descriptor
            write_and_flush(*control_endpoint,
                            std::span(config_descriptor).first(w_length));
            break;
          case 0x03:  // String Descriptor
            if (descriptor_index == 0) {
              auto const length =
                std::min<hal::usize>(lang_descriptor.size(), w_length);
              write_and_flush(*control_endpoint,
                              std::span(lang_descriptor).first(length));
            } else {
              write_string_descriptor(
                *control_endpoint, descriptor_index, w_length, strings);
            }
            break;
          default:
            break;
        }
      }
    } else if (hal::bit_extract<hal::bit_mask::from(5, 6)>(bm_request_type) ==
               0x1) {
      // Class-specific (CDC) request
      switch (b_request) {
        case cdc_get_line_coding:
          if (bm_request_type == 0xA1) {
            write_and_flush(*control_endpoint, line_coding);
          }
          break;
        case cdc_set_line_coding:
          if (bm_request_type == 0x21) {
            std::array<hal::byte, 8> host_rx{};
            auto const host_bytes = control_endpoint->read({ host_rx });
            if (host_bytes > 0) {
              std::copy_n(
                host_rx.begin(), line_coding.size(), line_coding.begin());
            }
            control_endpoint->write({}, control_time_limit);
            hal::write(*console, "cdc_set_line_coding\n");
          }
          break;
        case cdc_set_control_line_state:
          if (bm_request_type == 0x21) {
            bool const dtr = (w_value & 0x01) != 0;
            bool const rts = (w_value & 0x02) != 0;
            control_endpoint->write({}, control_time_limit);
            hal::print<32>(*console, "DTR = %d, RTS = %d\n", dtr, rts);
          }
          break;
        case cdc_send_break:
          if (bm_request_type == 0x21) {
            control_endpoint->write({}, control_time_limit);
            hal::write(*console, "SEND_BREAK\n");
          }
          break;
        default:
          break;
      }
    } else if (bm_request_type == 0x02) {
      // Standard endpoint request. `hal::usb::endpoint` (the common base of
      // every endpoint type) isn't part of the public interface, so the two
      // endpoint pairs are dispatched by hand instead of through a lookup
      // table of generic endpoint pointers.
      constexpr hal::u8 get_status = 0x00;
      constexpr hal::u8 clear_feature = 0x01;

      auto const ep_select = w_index & 0xF;
      bool const in_direction =
        hal::bit_extract<hal::bit_mask::from(7)>(w_index);

      bool const data_endpoint =
        ep_select == (serial_data_ep_out->info().number & 0xFU);
      hal::usb::endpoint_info const selected_info =
        data_endpoint
          ? (in_direction ? serial_data_ep_in->info()
                          : serial_data_ep_out->info())
          : (in_direction ? status_ep_in->info() : status_ep_out->info());

      switch (b_request) {
        case get_status: {
          std::array<hal::byte, 2> const status{
            static_cast<hal::byte>(selected_info.stalled), 0
          };
          write_and_flush(*control_endpoint, status);
          break;
        }
        case clear_feature:
          if (data_endpoint) {
            if (in_direction) {
              serial_data_ep_in->stall(false);
            } else {
              serial_data_ep_out->stall(false);
            }
          } else {
            if (in_direction) {
              status_ep_in->stall(false);
            } else {
              status_ep_out->stall(false);
            }
          }
          control_endpoint->write({}, control_time_limit);
          break;
        default:
          break;
      }
    }

    hal::print<16>(*console, "COMMAND[%zu]\n", command_count++);
  }
}
