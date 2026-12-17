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

module arm_mcu_demos;

import std;

import hal;
import hal.util;
import hal.usb;

/**
 * A virtual serial port over USB. Open it with any serial terminal.
 *
 * - Sends "Hello, World!" to the host every 4 seconds
 * - Sends the host's data back to it
 * - Prints DTR, RTS and the line settings to the console when they change
 */
void application()
{
  using namespace std::chrono_literals;

  auto clock = resources::clock();
  auto console = resources::console();

  std::array<hal::byte, 64> receive_buffer{};
  hal::usb::cdc_serial cdc(clock,
                           resources::usb_bulk_out_endpoint(),
                           resources::usb_bulk_in_endpoint(),
                           resources::usb_interrupt_in_endpoint(),
                           receive_buffer);
  hal::usb::cdc_serial::port port(cdc);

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
    cdc);

  hal::write(*console, "Open the USB serial port to talk to this demo.\n");

  auto send_deadline = hal::future_deadline(*clock, 4s);
  auto last_control_lines = cdc.control_lines();
  auto last_line_coding = cdc.line_coding();
  auto last_count = port.receive_count();

  while (true) {
    usb_enumerator.poll();

    // receive_count() never adds more bytes than the receive buffer holds, so
    // every new byte fits in here.
    std::array<hal::byte, 64> echo{};
    auto const received = port.receive_buffer();
    auto const count = port.receive_count();
    hal::usize length = 0;
    for (; last_count != count; last_count++) {
      echo[length] = received[last_count];
      length++;
    }
    if (length != 0) {
      port.write({ std::span(echo).first(length) });
    }

    auto const control_lines = cdc.control_lines();
    auto const line_coding = cdc.line_coding();
    if ((control_lines != last_control_lines) or
        (line_coding != last_line_coding)) {
      last_control_lines = control_lines;
      last_line_coding = line_coding;
      hal::print<64>(*console,
                     "dtr = %d, rts = %d, baud = %" PRIu32
                     ", data bits = %" PRIu8 "\n",
                     control_lines.dtr(),
                     control_lines.rts(),
                     line_coding.baud_rate(),
                     line_coding.data_bits());
    }

    if (clock->uptime() >= send_deadline) {
      hal::write(port, "Hello, World!\n");
      send_deadline = hal::future_deadline(*clock, 4s);
    }
  }
}
