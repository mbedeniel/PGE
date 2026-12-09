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

// Modbus client and PLC link against a fake PLC on the loopback interface (no hardware needed).

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

#include "fake_plc.hpp"
#include "montrac_hardware/modbus_tcp_client.hpp"
#include "montrac_hardware/plc_link.hpp"

using montrac_hardware::LinkSettings;
using montrac_hardware::ModbusError;
using montrac_hardware::ModbusTcpClient;
using montrac_hardware::PlcLink;
using montrac_hardware::ReadBlock;
using montrac_hardware::RegisterWrite;
using namespace std::chrono_literals;

namespace
{

// Waits until the condition holds, at most two seconds.
template<typename Condition>
bool eventually(Condition condition)
{
  for (int i = 0; i < 200; ++i) {
    if (condition()) {return true;}
    std::this_thread::sleep_for(10ms);
  }
  return condition();
}

LinkSettings settings(std::uint16_t port)
{
  LinkSettings s;
  s.host = "127.0.0.1";
  s.port = port;
  s.poll_period = 20ms;
  s.timeout = 300ms;
  s.reconnect_period = 50ms;
  return s;
}

}  // namespace

TEST(ReadBlocks, GroupsCloseRegisters)
{
  // Register map of the Montrac PLC program: one request is enough.
  const std::vector<ReadBlock> montrac = montrac_hardware::make_read_blocks(
    {110, 119, 120, 129, 130, 133, 140, 143, 150, 153, 160, 163, 170, 173}, 16, 120);
  ASSERT_EQ(montrac.size(), 1u);
  EXPECT_EQ(montrac[0].first, 110);
  EXPECT_EQ(montrac[0].count, 64);

  const std::vector<ReadBlock> apart = montrac_hardware::make_read_blocks({5, 3, 40, 4, 41}, 16, 120);
  ASSERT_EQ(apart.size(), 2u);
  EXPECT_EQ(apart[0].first, 3);
  EXPECT_EQ(apart[0].count, 3);
  EXPECT_EQ(apart[1].first, 40);
  EXPECT_EQ(apart[1].count, 2);

  const std::vector<ReadBlock> limited = montrac_hardware::make_read_blocks({0, 10, 20}, 16, 15);
  EXPECT_EQ(limited.size(), 2u);
}

TEST(ModbusTcpClient, ReadsAndWritesRegisters)
{
  FakePlc plc;
  plc.set(120, 1);
  plc.set(121, 0xBEEF);
  ModbusTcpClient client("127.0.0.1", plc.port(), 1, 300ms);
  const std::vector<std::uint16_t> values = client.read_holding_registers(120, 3);
  ASSERT_EQ(values.size(), 3u);
  EXPECT_EQ(values[0], 1);
  EXPECT_EQ(values[1], 0xBEEF);
  EXPECT_EQ(values[2], 0);
  client.write_single_register(110, 1);
  EXPECT_EQ(plc.get(110), 1);
  EXPECT_TRUE(client.connected());
}

TEST(ModbusTcpClient, PlcExceptionKeepsTheConnection)
{
  FakePlc plc;
  ModbusTcpClient client("127.0.0.1", plc.port(), 1, 300ms);
  EXPECT_THROW(client.read_holding_registers(950, 2), ModbusError);
  EXPECT_TRUE(client.connected());
  EXPECT_EQ(client.read_holding_registers(0, 1).size(), 1u);
}

TEST(ModbusTcpClient, UnreachablePlcFails)
{
  std::uint16_t port = 0;
  {
    FakePlc plc;
    port = plc.port();
  }   // nothing listens on this port any more
  ModbusTcpClient client("127.0.0.1", port, 1, 300ms);
  EXPECT_THROW(client.connect(), ModbusError);
  EXPECT_FALSE(client.connected());
  EXPECT_THROW(client.read_holding_registers(0, 1), ModbusError);
}

TEST(PlcLink, PollsAndWritesInItsThread)
{
  FakePlc plc;
  plc.set(125, 1);
  PlcLink link(settings(plc.port()), {120, 125, 170}, 8);
  link.start();

  std::vector<std::uint16_t> values(3, 99);
  bool connected = false;
  std::uint64_t polls = 0;
  ASSERT_TRUE(eventually([&]() {return link.try_read(values, connected, polls) && connected;}));
  EXPECT_EQ(values[0], 0);
  EXPECT_EQ(values[1], 1);

  ASSERT_TRUE(link.try_post({RegisterWrite{110, 1}, RegisterWrite{150, 1}}));
  EXPECT_TRUE(eventually([&]() {return plc.get(110) == 1 && plc.get(150) == 1;}));
  plc.set(170, 1);
  EXPECT_TRUE(eventually([&]() {link.try_read(values, connected, polls); return values[2] == 1;}));

  link.stop();
  link.write_now(110, 0);
  EXPECT_EQ(plc.get(110), 0);
  link.close();
}

TEST(PlcLink, QueueLimit)
{
  FakePlc plc;
  PlcLink link(settings(plc.port()), {120}, 2);
  EXPECT_FALSE(link.try_post({RegisterWrite{1, 1}, RegisterWrite{2, 1}, RegisterWrite{3, 1}}));
}

TEST(PlcLink, StartFailsWithoutPlc)
{
  std::uint16_t port = 0;
  {
    FakePlc plc;
    port = plc.port();
  }
  PlcLink link(settings(port), {120}, 4);
  EXPECT_THROW(link.start(), ModbusError);
}

TEST(PlcLink, ReconnectsAfterALoss)
{
  auto plc = std::make_unique<FakePlc>();
  const std::uint16_t port = plc->port();
  PlcLink link(settings(port), {120}, 4);
  link.start();
  std::vector<std::uint16_t> values(1, 0);
  bool connected = false;
  std::uint64_t polls = 0;
  ASSERT_TRUE(eventually([&]() {return link.try_read(values, connected, polls) && connected;}));

  plc.reset();   // the PLC goes away
  EXPECT_TRUE(eventually([&]() {link.try_read(values, connected, polls); return !connected;}));
  EXPECT_FALSE(link.last_error().empty());

  plc = std::make_unique<FakePlc>(false, port);   // and comes back
  plc->set(120, 7);
  EXPECT_TRUE(eventually([&]() {
      link.try_read(values, connected, polls);
      return connected && values[0] == 7;
    }));
  link.stop();
}
