// Copyright 2026 Niel MBEDE
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MONTRAC_HARDWARE__MODBUS_TCP_CLIENT_HPP_
#define MONTRAC_HARDWARE__MODBUS_TCP_CLIENT_HPP_

#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace montrac_hardware
{

/// Error of the Modbus link: network, timeout, malformed reply or exception sent by the PLC.
class ModbusError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/// Modbus TCP client for the holding registers of the PLC (%MW words on the Schneider M340).
///
/// Only the two functions the Montrac needs: read holding registers (function 3) and write a
/// single register (function 6). Blocking calls with a timeout, for a thread that is not the
/// control loop. No ROS dependency. Register addresses are protocol addresses: address n is %MWn.
class ModbusTcpClient
{
public:
  ModbusTcpClient(
    std::string host, std::uint16_t port, std::uint8_t unit_id, std::chrono::milliseconds timeout);
  ~ModbusTcpClient();
  ModbusTcpClient(const ModbusTcpClient &) = delete;
  ModbusTcpClient & operator=(const ModbusTcpClient &) = delete;

  void connect();
  void close();
  bool connected() const {return socket_ >= 0;}

  std::vector<std::uint16_t> read_holding_registers(std::uint16_t address, std::uint16_t count);
  void write_single_register(std::uint16_t address, std::uint16_t value);

private:
  /// Sends one request and returns the PDU of the reply (function code first). Closes the
  /// connection and throws ModbusError on any failure.
  std::vector<std::uint8_t> transact(const std::vector<std::uint8_t> & request_pdu);
  void send_all(const std::uint8_t * data, std::size_t size);
  void receive_all(std::uint8_t * data, std::size_t size);
  [[noreturn]] void fail(const std::string & what);

  std::string host_;
  std::uint16_t port_;
  std::uint8_t unit_id_;
  std::chrono::milliseconds timeout_;
  int socket_{-1};
  std::uint16_t transaction_{0};
};

}  // namespace montrac_hardware

#endif  // MONTRAC_HARDWARE__MODBUS_TCP_CLIENT_HPP_
