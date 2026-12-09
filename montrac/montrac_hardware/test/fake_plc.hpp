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

#ifndef FAKE_PLC_HPP_
#define FAKE_PLC_HPP_

// Modbus TCP server on the loopback interface, for the tests: holding registers 0 to 999,
// functions 3 and 6; addresses from 900 on answer "illegal data address". Optionally, it behaves
// like the switch program of the Montrac PLC: a 1 written in a request register (A1 right 101,
// A1 left 102, ...) sets the position feedback (right 160.., left 170..) and clears the request.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

class FakePlc
{
public:
  explicit FakePlc(bool montrac_switches = false, std::uint16_t port = 0)
  : registers_(1000, 0), montrac_switches_(montrac_switches)
  {
    listener_ = ::socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    ::setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(port);   // 0: any free port
    ::bind(listener_, reinterpret_cast<sockaddr *>(&address), sizeof(address));
    socklen_t length = sizeof(address);
    ::getsockname(listener_, reinterpret_cast<sockaddr *>(&address), &length);
    port_ = ntohs(address.sin_port);
    ::listen(listener_, 4);
    running_ = true;
    thread_ = std::thread([this]() {serve();});
  }

  ~FakePlc()
  {
    running_ = false;
    thread_.join();
    ::close(listener_);
  }

  std::uint16_t port() const {return port_;}

  std::uint16_t get(std::size_t address)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return registers_.at(address);
  }

  void set(std::size_t address, std::uint16_t value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    registers_.at(address) = value;
  }

  int writes() const {return writes_;}

private:
  void serve()
  {
    while (running_) {
      pollfd waiting{listener_, POLLIN, 0};
      if (::poll(&waiting, 1, 50) != 1) {
        continue;
      }
      const int client = ::accept(listener_, nullptr, nullptr);
      if (client < 0) {
        continue;
      }
      while (running_ && handle(client)) {
      }
      ::close(client);
    }
  }

  bool receive(int fd, std::uint8_t * data, std::size_t size)
  {
    while (size > 0) {
      pollfd waiting{fd, POLLIN, 0};
      if (::poll(&waiting, 1, 50) != 1) {
        if (!running_) {return false;}
        continue;
      }
      const ssize_t got = ::recv(fd, data, size, 0);
      if (got <= 0) {return false;}
      data += got;
      size -= static_cast<std::size_t>(got);
    }
    return true;
  }

  bool handle(int fd)
  {
    std::uint8_t header[7];
    if (!receive(fd, header, 7)) {return false;}
    const std::size_t length = static_cast<std::size_t>((header[4] << 8) | header[5]);
    std::vector<std::uint8_t> pdu(length - 1);
    if (!receive(fd, pdu.data(), pdu.size())) {return false;}
    const unsigned address = static_cast<unsigned>((pdu[1] << 8) | pdu[2]);
    const unsigned value = static_cast<unsigned>((pdu[3] << 8) | pdu[4]);
    std::vector<std::uint8_t> reply;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (pdu[0] == 3 && address + value <= 900) {
        reply = {3, static_cast<std::uint8_t>(2 * value)};
        for (unsigned i = 0; i < value; ++i) {
          reply.push_back(static_cast<std::uint8_t>(registers_[address + i] >> 8));
          reply.push_back(static_cast<std::uint8_t>(registers_[address + i] & 0xFF));
        }
      } else if (pdu[0] == 6 && address < 900) {
        registers_[address] = static_cast<std::uint16_t>(value);
        ++writes_;
        if (montrac_switches_) {
          apply_switch_program();
        }
        reply = pdu;
      } else {
        reply = {static_cast<std::uint8_t>(pdu[0] | 0x80), 2};
      }
    }
    std::vector<std::uint8_t> frame = {header[0], header[1], 0, 0,
      static_cast<std::uint8_t>((reply.size() + 1) >> 8),
      static_cast<std::uint8_t>((reply.size() + 1) & 0xFF), header[6]};
    frame.insert(frame.end(), reply.begin(), reply.end());
    return ::send(fd, frame.data(), frame.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(frame.size());
  }

  // Request registers 101..108 (A1 right, A1 left, A2 right, ..., A12 left); feedback right
  // 160..163 and left 170..173 in the order A1, A2, A11, A12.
  void apply_switch_program()
  {
    for (unsigned sw = 0; sw < 4; ++sw) {
      for (unsigned side = 0; side < 2; ++side) {
        std::uint16_t & request = registers_[101 + 2 * sw + side];
        if (request == 1) {
          request = 0;
          registers_[160 + sw] = side == 0 ? 1 : 0;
          registers_[170 + sw] = side == 1 ? 1 : 0;
        }
      }
    }
  }

  std::vector<std::uint16_t> registers_;
  bool montrac_switches_;
  std::mutex mutex_;
  int listener_{-1};
  std::uint16_t port_{0};
  std::atomic<bool> running_{false};
  std::atomic<int> writes_{0};
  std::thread thread_;
};

#endif  // FAKE_PLC_HPP_
