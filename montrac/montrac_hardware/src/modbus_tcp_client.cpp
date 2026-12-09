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

#include "montrac_hardware/modbus_tcp_client.hpp"

#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <utility>

namespace montrac_hardware
{

namespace
{

constexpr std::uint8_t kReadHoldingRegisters = 3;
constexpr std::uint8_t kWriteSingleRegister = 6;
constexpr std::uint16_t kMaxReadCount = 125;   // Modbus limit for function 3

std::string exception_name(std::uint8_t code)
{
  switch (code) {
    case 1: return "illegal function";
    case 2: return "illegal data address";
    case 3: return "illegal data value";
    case 4: return "server device failure";
    case 6: return "server device busy";
    default: return "exception " + std::to_string(code);
  }
}

}  // namespace

ModbusTcpClient::ModbusTcpClient(
  std::string host, std::uint16_t port, std::uint8_t unit_id, std::chrono::milliseconds timeout)
: host_(std::move(host)), port_(port), unit_id_(unit_id), timeout_(timeout)
{
}

ModbusTcpClient::~ModbusTcpClient()
{
  close();
}

void ModbusTcpClient::close()
{
  if (socket_ >= 0) {
    ::close(socket_);
    socket_ = -1;
  }
}

void ModbusTcpClient::fail(const std::string & what)
{
  close();
  throw ModbusError(host_ + ":" + std::to_string(port_) + ": " + what);
}

void ModbusTcpClient::connect()
{
  close();
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  addrinfo * addresses = nullptr;
  const std::string port = std::to_string(port_);
  const int resolved = ::getaddrinfo(host_.c_str(), port.c_str(), &hints, &addresses);
  if (resolved != 0) {
    fail(std::string("cannot resolve the address (") + ::gai_strerror(resolved) + ")");
  }

  std::string last_error = "no address";
  for (addrinfo * address = addresses; address != nullptr; address = address->ai_next) {
    const int fd = ::socket(address->ai_family, address->ai_socktype, address->ai_protocol);
    if (fd < 0) {
      last_error = std::strerror(errno);
      continue;
    }
    // Non-blocking connect, so that an unreachable PLC fails after the timeout.
    const int flags = ::fcntl(fd, F_GETFL, 0);
    ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    int result = ::connect(fd, address->ai_addr, address->ai_addrlen);
    if (result < 0 && errno == EINPROGRESS) {
      pollfd waiting{fd, POLLOUT, 0};
      const int ready = ::poll(&waiting, 1, static_cast<int>(timeout_.count()));
      if (ready == 1) {
        int error = 0;
        socklen_t length = sizeof(error);
        ::getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &length);
        result = error == 0 ? 0 : -1;
        errno = error;
      } else {
        result = -1;
        errno = ready == 0 ? ETIMEDOUT : errno;
      }
    }
    if (result == 0) {
      ::fcntl(fd, F_SETFL, flags);
      timeval tv{};
      tv.tv_sec = static_cast<time_t>(timeout_.count() / 1000);
      tv.tv_usec = static_cast<suseconds_t>((timeout_.count() % 1000) * 1000);
      ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
      ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
      int one = 1;
      ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
      socket_ = fd;
      break;
    }
    last_error = errno == ETIMEDOUT ? "connection timed out" : std::strerror(errno);
    ::close(fd);
  }
  ::freeaddrinfo(addresses);
  if (socket_ < 0) {
    fail("cannot connect (" + last_error + ")");
  }
}

void ModbusTcpClient::send_all(const std::uint8_t * data, std::size_t size)
{
  while (size > 0) {
    const ssize_t sent = ::send(socket_, data, size, MSG_NOSIGNAL);
    if (sent <= 0) {
      if (sent < 0 && errno == EINTR) {continue;}
      fail(sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) ? "send timed out" :
        std::string("send failed (") + std::strerror(errno) + ")");
    }
    data += sent;
    size -= static_cast<std::size_t>(sent);
  }
}

void ModbusTcpClient::receive_all(std::uint8_t * data, std::size_t size)
{
  while (size > 0) {
    const ssize_t received = ::recv(socket_, data, size, 0);
    if (received == 0) {
      fail("connection closed by the PLC");
    }
    if (received < 0) {
      if (errno == EINTR) {continue;}
      fail(errno == EAGAIN || errno == EWOULDBLOCK ? "no reply (timeout)" :
        std::string("receive failed (") + std::strerror(errno) + ")");
    }
    data += received;
    size -= static_cast<std::size_t>(received);
  }
}

std::vector<std::uint8_t> ModbusTcpClient::transact(const std::vector<std::uint8_t> & request_pdu)
{
  if (socket_ < 0) {
    connect();
  }
  ++transaction_;
  // MBAP header: transaction id, protocol id (0), length of what follows, unit id.
  const std::uint16_t length = static_cast<std::uint16_t>(request_pdu.size() + 1);
  std::vector<std::uint8_t> frame = {
    static_cast<std::uint8_t>(transaction_ >> 8), static_cast<std::uint8_t>(transaction_ & 0xFF),
    0, 0,
    static_cast<std::uint8_t>(length >> 8), static_cast<std::uint8_t>(length & 0xFF),
    unit_id_};
  frame.insert(frame.end(), request_pdu.begin(), request_pdu.end());
  send_all(frame.data(), frame.size());

  std::uint8_t header[7];
  receive_all(header, sizeof(header));
  const std::uint16_t transaction = static_cast<std::uint16_t>((header[0] << 8) | header[1]);
  const std::uint16_t protocol = static_cast<std::uint16_t>((header[2] << 8) | header[3]);
  const std::uint16_t reply_length = static_cast<std::uint16_t>((header[4] << 8) | header[5]);
  if (transaction != transaction_ || protocol != 0 || reply_length < 2 || reply_length > 254) {
    fail("malformed reply header");
  }
  std::vector<std::uint8_t> pdu(reply_length - 1u);
  receive_all(pdu.data(), pdu.size());

  if (pdu[0] == (request_pdu[0] | 0x80)) {
    const std::uint8_t code = pdu.size() > 1 ? pdu[1] : 0;
    // The PLC answered: the link is fine, only this request is refused.
    throw ModbusError(host_ + ":" + std::to_string(port_) + ": the PLC refused the request (" +
            exception_name(code) + ")");
  }
  if (pdu[0] != request_pdu[0]) {
    fail("reply to another function");
  }
  return pdu;
}

std::vector<std::uint16_t> ModbusTcpClient::read_holding_registers(
  std::uint16_t address, std::uint16_t count)
{
  if (count == 0 || count > kMaxReadCount) {
    throw ModbusError("read of " + std::to_string(count) + " registers: 1 to 125 allowed");
  }
  const std::vector<std::uint8_t> pdu = transact({
      kReadHoldingRegisters,
      static_cast<std::uint8_t>(address >> 8), static_cast<std::uint8_t>(address & 0xFF),
      static_cast<std::uint8_t>(count >> 8), static_cast<std::uint8_t>(count & 0xFF)});
  if (pdu.size() != 2u + 2u * count || pdu[1] != 2u * count) {
    fail("reply of the wrong size to a read of " + std::to_string(count) + " registers");
  }
  std::vector<std::uint16_t> values(count);
  for (std::uint16_t i = 0; i < count; ++i) {
    values[i] = static_cast<std::uint16_t>((pdu[2 + 2 * i] << 8) | pdu[3 + 2 * i]);
  }
  return values;
}

void ModbusTcpClient::write_single_register(std::uint16_t address, std::uint16_t value)
{
  const std::vector<std::uint8_t> request = {
    kWriteSingleRegister,
    static_cast<std::uint8_t>(address >> 8), static_cast<std::uint8_t>(address & 0xFF),
    static_cast<std::uint8_t>(value >> 8), static_cast<std::uint8_t>(value & 0xFF)};
  const std::vector<std::uint8_t> pdu = transact(request);
  if (pdu != request) {   // the reply echoes the request
    fail("reply that does not echo the write");
  }
}

}  // namespace montrac_hardware
