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

export module hal.arm_mcu.stm32f1:usb;

import std;

import hal;

namespace hal::stm32f1 {
/**
 * @brief STM32F1 USB device peripheral, and its control endpoint
 *
 * Owns the USB peripheral and keeps it powered for as long as it lives. It is
 * the `hal::usb::control_endpoint` (endpoint 0). The other endpoints come in
 * IN/OUT pairs, `usb::bulk_endpoints` and `usb::interrupt_endpoints`,
 * constructed from a `usb` and kept no longer than it.
 *
 * The peripheral has 8 endpoint numbers. Endpoint 0 is the control endpoint,
 * so up to 7 pairs can exist at once. Each pair takes one number, and both of
 * its halves share it, because the hardware gives the IN and OUT halves of a
 * number the same transfer type.
 *
 * Packets live in the peripheral's 512 bytes of packet memory. The table that
 * points into it takes 64 bytes and the control endpoint 128 (64 each way),
 * which leaves 320 bytes for the pairs. A pair takes twice its packet size.
 *
 * A write fills the endpoint's packet memory and sends a packet each time it
 * fills up. Writing nothing (`write({})`) sends what is left, or a zero length
 * packet if nothing is.
 *
 * On the STM32F103, USB and CAN1 share their packet memory and can't run at
 * the same time, so the driver also claims CAN1.
 *
 * @warning Ported from v1 but not yet tested on hardware.
 *
 * The D+ pull-up resistor that tells the host a device is present is not part
 * of this peripheral. Boards either fit one or drive one from a GPIO.
 *
 * Usage, a CDC serial port with libhal-usb's enumerator:
 *
 * ```cpp
 * static hal::stm32f1::usb usb1;
 * static hal::stm32f1::usb::bulk_endpoints data(usb1);
 * static hal::stm32f1::usb::interrupt_endpoints status(usb1);
 *
 * // usb_cdc_serial is the application's hal::usb::interface
 * static usb_cdc_serial serial(data.in, data.out, status.in);
 * static hal::usb::inplace_enumerator enumerator(usb1, device_info, serial);
 * while (true) {
 *   enumerator.poll();
 * }
 * ```
 */
export class usb final : public hal::usb::control_endpoint
{
public:
  template<class In, class Out>
  class endpoints;

  /// An IN/OUT pair of bulk endpoints
  using bulk_endpoints =
    endpoints<hal::usb::bulk_in_endpoint, hal::usb::bulk_out_endpoint>;
  /// An IN/OUT pair of interrupt endpoints
  using interrupt_endpoints = endpoints<hal::usb::interrupt_in_endpoint,
                                        hal::usb::interrupt_out_endpoint>;

  /// The most bytes one packet of an endpoint carries
  enum class packet_size : u8
  {
    bytes8 = 8,
    bytes16 = 16,
    bytes32 = 32,
    bytes64 = 64,
  };

  /// Settings applied when a `hal::stm32f1::usb` is constructed
  struct settings
  {
    /// How long a write waits for the host to take a packet before throwing
    /// `hal::timed_out`. A host only takes packets from an IN endpoint while
    /// software on it reads that endpoint.
    std::chrono::milliseconds write_time_limit = std::chrono::milliseconds(10);
  };

  /// How many endpoint numbers the peripheral has, including the control
  /// endpoint's
  static constexpr u8 endpoint_count = 8;

  /**
   * @brief Claim the USB peripheral and power it on, with default settings
   *
   * @throws hal::device_or_resource_busy - if another driver has claimed USB,
   * CAN1 (which shares USB's memory), PA11 or PA12
   * @throws hal::operation_not_supported - if the USB clock isn't 48 MHz
   */
  usb();

  /**
   * @brief Claim the USB peripheral and power it on
   *
   * It starts with the device function enabled at address 0, ready for the
   * host's bus reset.
   *
   * @param p_settings - how long writes wait
   * @throws hal::device_or_resource_busy - if another driver has claimed USB,
   * CAN1 (which shares USB's memory), PA11 or PA12
   * @throws hal::operation_not_supported - if the USB clock isn't 48 MHz
   */
  explicit usb(settings const& p_settings);

  usb(usb const&) = delete;
  usb& operator=(usb const&) = delete;
  usb(usb&&) = delete;
  usb& operator=(usb&&) = delete;

  /// Disable USB's interrupts, power it off and release its claims
  ~usb();

private:
  [[nodiscard]] hal::usb::endpoint_info driver_info() const override;
  void driver_stall(bool p_should_stall) override;
  void driver_reset() override;
  void driver_connect(bool p_should_connect) override;
  void driver_set_address(u8 p_address) override;
  /**
   * @throws hal::operation_not_permitted - if the bus is suspended and the host
   * hasn't allowed the device to wake it
   * @throws hal::timed_out - if the host doesn't take a packet within the write
   * time limit
   */
  void driver_write(mem::scatter_span<byte const> p_data) override;
  usize driver_read(mem::scatter_span<byte> p_buffer) override;
  void driver_on_bus_event(hal::usb::bus_event_callback& p_callback) override;
  void driver_clear_bus_event() noexcept override;
  void driver_remote_wakeup_enable(bool p_enabled) override;
  bool driver_remote_wakeup_granted() override;
  void driver_acknowledge_sleep(bool p_acknowledge) override;
  hal::usb::lpm_support driver_supports_lpm() override;

  static void interrupt_handler();

  void handle_bus_reset() noexcept;
  void configure_endpoint(u8 p_endpoint) noexcept;
  u8 claim_endpoint(u8 p_type, packet_size p_size);
  void release_endpoint(u8 p_endpoint) noexcept;
  void write(u8 p_endpoint, mem::scatter_span<byte const> p_data);
  void transmit(u8 p_endpoint);
  usize read(u8 p_endpoint, mem::scatter_span<byte> p_buffer);

  std::array<hal::notifier, endpoint_count> m_transmit_notifiers{};
  std::array<hal::usb::receive_callback* volatile, endpoint_count>
    m_receive_callbacks{};
  hal::usb::bus_event_callback* volatile m_bus_event_callback = nullptr;
  std::chrono::milliseconds m_write_time_limit;
  /// Packet size of each claimed endpoint, 0 if the number is free. The
  /// buffer table in packet memory holds where each endpoint's packets are.
  std::array<u8, endpoint_count> m_packet_sizes{};
  /// Transfer type of each claimed endpoint, as the EPnR EP_TYPE field
  std::array<u8, endpoint_count> m_types{};
  /// Bytes of each endpoint's current received packet already read
  std::array<u8, endpoint_count> m_bytes_read{};
  /// Whether the host allows the device to wake it from suspend
  bool m_remote_wakeup = false;
};

/**
 * @brief An IN/OUT endpoint pair of one transfer type
 *
 * Claims a free endpoint number of a `usb`, which must outlive it, and packet
 * memory for both halves. `in` sends to the host and `out` receives from it.
 * The pair can't be moved, so build it where it will live.
 *
 * ```cpp
 * static hal::stm32f1::usb usb1;
 * static hal::stm32f1::usb::bulk_endpoints data(usb1);
 * hal::usb::bulk_in_endpoint& to_host = data.in;
 * hal::usb::bulk_out_endpoint& from_host = data.out;
 * ```
 *
 * @tparam In - the IN interface: `hal::usb::bulk_in_endpoint` or
 * `hal::usb::interrupt_in_endpoint`
 * @tparam Out - the OUT interface of the same transfer type
 */
template<class In, class Out>
class usb::endpoints
{
public:
  /// The IN half, which sends to the host
  class in_endpoint final : public In
  {
  public:
    in_endpoint(in_endpoint const&) = delete;
    in_endpoint& operator=(in_endpoint const&) = delete;
    in_endpoint(in_endpoint&&) = delete;
    in_endpoint& operator=(in_endpoint&&) = delete;
    ~in_endpoint() = default;

  private:
    friend class endpoints;
    explicit in_endpoint(endpoints& p_pair);

    [[nodiscard]] hal::usb::endpoint_info driver_info() const override;
    void driver_stall(bool p_should_stall) override;
    void driver_reset() override;
    /**
     * @throws hal::operation_not_permitted - if the bus is suspended and the
     * host hasn't allowed the device to wake it
     * @throws hal::timed_out - if the host doesn't take a packet within the
     * write time limit
     */
    void driver_write(mem::scatter_span<byte const> p_data) override;

    endpoints* m_pair;
  };

  /// The OUT half, which receives from the host
  class out_endpoint final : public Out
  {
  public:
    out_endpoint(out_endpoint const&) = delete;
    out_endpoint& operator=(out_endpoint const&) = delete;
    out_endpoint(out_endpoint&&) = delete;
    out_endpoint& operator=(out_endpoint&&) = delete;
    ~out_endpoint() = default;

  private:
    friend class endpoints;
    explicit out_endpoint(endpoints& p_pair);

    [[nodiscard]] hal::usb::endpoint_info driver_info() const override;
    void driver_stall(bool p_should_stall) override;
    void driver_reset() override;
    void driver_on_receive(hal::usb::receive_callback& p_callback) override;
    void driver_clear_receive() noexcept override;
    usize driver_read(mem::scatter_span<byte> p_buffer) override;

    endpoints* m_pair;
  };

  /// 64 bytes for bulk pairs, 16 for interrupt pairs
  static constexpr packet_size default_packet_size =
    std::is_base_of_v<hal::usb::bulk_in_endpoint, In> ? packet_size::bytes64
                                                      : packet_size::bytes16;

  /**
   * @brief Claim a free endpoint number and packet memory for both halves
   *
   * @param p_usb - the USB driver to claim from
   * @param p_packet_size - the most bytes one packet carries, each way
   * @throws hal::device_or_resource_busy - if all 7 endpoint numbers are in
   * use, or not enough packet memory is free
   */
  explicit endpoints(hal::ref<usb> p_usb [[clang::lifetimebound]],
                     packet_size p_packet_size = default_packet_size);

  endpoints(endpoints const&) = delete;
  endpoints& operator=(endpoints const&) = delete;
  endpoints(endpoints&&) = delete;
  endpoints& operator=(endpoints&&) = delete;

  /// Disable both halves and hand the number and memory back to the driver
  ~endpoints();

  /// The IN half, which sends to the host
  in_endpoint in;
  /// The OUT half, which receives from the host
  out_endpoint out;

private:
  hal::ref<usb> m_usb;
  u8 m_number;
};
}  // namespace hal::stm32f1
