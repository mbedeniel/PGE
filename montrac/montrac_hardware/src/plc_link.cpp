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

#include "montrac_hardware/plc_link.hpp"

#include <algorithm>

namespace montrac_hardware
{

std::vector<ReadBlock> make_read_blocks(
  std::vector<std::uint16_t> registers, std::uint16_t max_gap, std::uint16_t max_count)
{
  std::sort(registers.begin(), registers.end());
  registers.erase(std::unique(registers.begin(), registers.end()), registers.end());
  std::vector<ReadBlock> blocks;
  for (const std::uint16_t address : registers) {
    if (!blocks.empty()) {
      ReadBlock & last = blocks.back();
      const unsigned end = static_cast<unsigned>(last.first) + last.count;   // first after the block
      const unsigned span = static_cast<unsigned>(address) - last.first + 1u;
      if (address - end <= max_gap && span <= max_count) {
        last.count = static_cast<std::uint16_t>(span);
        continue;
      }
    }
    blocks.push_back(ReadBlock{address, 1});
  }
  return blocks;
}

PlcLink::PlcLink(
  LinkSettings settings, std::vector<std::uint16_t> read_registers, std::size_t max_pending)
: settings_(std::move(settings)),
  registers_(std::move(read_registers)),
  client_(settings_.host, settings_.port, settings_.unit_id, settings_.timeout),
  max_pending_(max_pending)
{
  blocks_ = make_read_blocks(registers_, 16, 120);
  for (const std::uint16_t address : registers_) {
    for (std::size_t b = 0; b < blocks_.size(); ++b) {
      if (address >= blocks_[b].first && address < blocks_[b].first + blocks_[b].count) {
        slots_.emplace_back(b, address - blocks_[b].first);
        break;
      }
    }
  }
  values_.assign(registers_.size(), 0);
  pending_.reserve(max_pending_);
  sending_.reserve(max_pending_);
  block_values_.resize(blocks_.size());
}

PlcLink::~PlcLink()
{
  stop();
  close();
}

void PlcLink::start()
{
  stop();
  client_.connect();
  poll_once();   // throws if the PLC does not answer
  running_ = true;
  thread_ = std::thread([this]() {run();});
}

void PlcLink::stop()
{
  running_ = false;
  wake_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
}

void PlcLink::close()
{
  client_.close();
  std::lock_guard<std::mutex> lock(data_mutex_);
  connected_ = false;
}

void PlcLink::write_now(std::uint16_t address, std::uint16_t value)
{
  if (running_) {
    throw ModbusError("write_now() while the link thread runs");
  }
  client_.write_single_register(address, value);
}

bool PlcLink::try_read(std::vector<std::uint16_t> & values, bool & connected, std::uint64_t & polls)
{
  std::unique_lock<std::mutex> lock(data_mutex_, std::try_to_lock);
  if (!lock.owns_lock()) {
    return false;
  }
  std::copy(values_.begin(), values_.end(), values.begin());
  connected = connected_;
  polls = polls_;
  return true;
}

bool PlcLink::try_post(const std::vector<RegisterWrite> & writes)
{
  std::unique_lock<std::mutex> lock(data_mutex_, std::try_to_lock);
  if (!lock.owns_lock() || pending_.size() + writes.size() > max_pending_) {
    return false;
  }
  pending_.insert(pending_.end(), writes.begin(), writes.end());
  lock.unlock();
  wake_.notify_all();
  return true;
}

std::string PlcLink::last_error() const
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  return last_error_;
}

void PlcLink::poll_once()
{
  for (std::size_t b = 0; b < blocks_.size(); ++b) {
    block_values_[b] = client_.read_holding_registers(blocks_[b].first, blocks_[b].count);
  }
  std::lock_guard<std::mutex> lock(data_mutex_);
  for (std::size_t i = 0; i < slots_.size(); ++i) {
    values_[i] = block_values_[slots_[i].first][slots_[i].second];
  }
  connected_ = true;
  ++polls_;
}

void PlcLink::run()
{
  auto next_poll = std::chrono::steady_clock::now();
  while (running_) {
    if (!client_.connected()) {
      try {
        client_.connect();
      } catch (const ModbusError & error) {
        {
          std::lock_guard<std::mutex> lock(data_mutex_);
          connected_ = false;
          last_error_ = error.what();
        }
        std::unique_lock<std::mutex> lock(wake_mutex_);
        wake_.wait_for(lock, settings_.reconnect_period, [this]() {return !running_;});
        continue;
      }
    }

    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      sending_.swap(pending_);
    }
    try {
      for (const RegisterWrite & write : sending_) {
        client_.write_single_register(write.address, write.value);
      }
      sending_.clear();
      if (std::chrono::steady_clock::now() >= next_poll) {
        next_poll = std::chrono::steady_clock::now() + settings_.poll_period;
        poll_once();
      }
    } catch (const ModbusError & error) {
      // A broken connection is closed by the client and reopened above. Writes not sent are
      // dropped: the control loop posts them again while the value read differs. connected
      // means "the last exchange succeeded", so that stale values are never taken as fresh.
      sending_.clear();
      std::lock_guard<std::mutex> lock(data_mutex_);
      connected_ = false;
      last_error_ = error.what();
    }

    std::unique_lock<std::mutex> lock(wake_mutex_);
    wake_.wait_until(lock, next_poll, [this]() {
        if (!running_) {return true;}
        std::lock_guard<std::mutex> data_lock(data_mutex_);
        return !pending_.empty();
      });
  }
}

}  // namespace montrac_hardware
