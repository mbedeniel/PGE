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

#ifndef MONTRAC_HARDWARE__PLC_LINK_HPP_
#define MONTRAC_HARDWARE__PLC_LINK_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "montrac_hardware/modbus_tcp_client.hpp"

namespace montrac_hardware
{

struct LinkSettings
{
  std::string host;
  std::uint16_t port{502};
  std::uint8_t unit_id{1};
  std::chrono::milliseconds poll_period{100};       // one read of every register per period
  std::chrono::milliseconds timeout{500};           // connection and reply timeout
  std::chrono::milliseconds reconnect_period{1000};  // wait between two connection attempts
};

/// Block of contiguous registers read with one request.
struct ReadBlock
{
  std::uint16_t first{0};
  std::uint16_t count{0};
};

/// Groups registers into as few read requests as possible: two registers go in the same block if
/// at most max_gap unused registers separate them and the block stays within max_count registers.
std::vector<ReadBlock> make_read_blocks(
  std::vector<std::uint16_t> registers, std::uint16_t max_gap, std::uint16_t max_count);

struct RegisterWrite
{
  std::uint16_t address{0};
  std::uint16_t value{0};
};

/// Link with the PLC, without ROS: a thread reads the registers every poll period and sends the
/// writes posted by the control loop. The control loop only copies values in and out with
/// try_read() and try_post(), which never block, as ros2_control requires of read() and write().
/// If the link breaks, the thread reconnects by itself; meanwhile connected() is false and the
/// last values read are kept.
class PlcLink
{
public:
  /// read_registers: registers read on every poll; try_read() returns them in this order.
  /// max_pending: most writes waiting at a time (memory reserved here, not in the control loop).
  PlcLink(LinkSettings settings, std::vector<std::uint16_t> read_registers, std::size_t max_pending);
  ~PlcLink();
  PlcLink(const PlcLink &) = delete;
  PlcLink & operator=(const PlcLink &) = delete;

  /// Connects, reads every register once, then starts the thread. Throws ModbusError.
  void start();
  /// Stops the thread; the connection stays open for write_now().
  void stop();
  /// Write done at once, only while the thread is stopped (safe state on deactivation).
  void write_now(std::uint16_t address, std::uint16_t value);
  void close();

  /// Copies the last values read. Returns false, without waiting, if the thread is updating them.
  bool try_read(std::vector<std::uint16_t> & values, bool & connected, std::uint64_t & polls);
  /// Queues writes for the thread. Returns false, without waiting, if the queue is busy or full.
  bool try_post(const std::vector<RegisterWrite> & writes);
  /// Last error of the link, for the log (not for the control loop).
  std::string last_error() const;

private:
  void run();
  void poll_once();

  LinkSettings settings_;
  std::vector<std::uint16_t> registers_;
  std::vector<ReadBlock> blocks_;
  std::vector<std::pair<std::size_t, std::size_t>> slots_;   // (block, offset) of each register
  ModbusTcpClient client_;

  mutable std::mutex data_mutex_;
  std::vector<std::uint16_t> values_;
  bool connected_{false};
  std::uint64_t polls_{0};
  std::vector<RegisterWrite> pending_;
  std::size_t max_pending_;
  std::string last_error_;

  std::vector<RegisterWrite> sending_;   // used by the thread only
  std::vector<std::vector<std::uint16_t>> block_values_;

  std::mutex wake_mutex_;
  std::condition_variable wake_;
  std::atomic<bool> running_{false};
  std::thread thread_;
};

}  // namespace montrac_hardware

#endif  // MONTRAC_HARDWARE__PLC_LINK_HPP_
