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

// Reads or writes holding registers of the PLC, without ROS: first test of the link (step 1 of the
// Montrac plan), before the hardware system is started.
//
//   montrac_plc_probe HOST read ADDRESS [COUNT]   e.g. read 120 24: PS, CPI sensors
//   montrac_plc_probe HOST write ADDRESS VALUE    e.g. write 110 1: let a shuttle pass ST1
//   option --port PORT (default 502)

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "montrac_hardware/modbus_tcp_client.hpp"

namespace
{

int usage()
{
  std::cerr << "usage: montrac_plc_probe HOST [--port PORT] read ADDRESS [COUNT]\n"
            << "       montrac_plc_probe HOST [--port PORT] write ADDRESS VALUE\n";
  return 2;
}

bool to_uint16(const std::string & text, std::uint16_t & value)
{
  char * end = nullptr;
  const unsigned long parsed = std::strtoul(text.c_str(), &end, 10);
  if (text.empty() || *end != '\0' || parsed > 65535) {
    return false;
  }
  value = static_cast<std::uint16_t>(parsed);
  return true;
}

}  // namespace

int main(int argc, char ** argv)
{
  std::vector<std::string> args(argv + 1, argv + argc);
  std::uint16_t port = 502;
  for (std::size_t i = 0; i + 1 < args.size(); ++i) {
    if (args[i] == "--port") {
      if (!to_uint16(args[i + 1], port)) {return usage();}
      args.erase(args.begin() + static_cast<long>(i), args.begin() + static_cast<long>(i) + 2);
      break;
    }
  }
  if (args.size() < 3) {
    return usage();
  }
  const std::string & host = args[0];
  const std::string & action = args[1];
  std::uint16_t address = 0;
  std::uint16_t second = 1;
  if (!to_uint16(args[2], address) || (args.size() > 3 && !to_uint16(args[3], second))) {
    return usage();
  }

  try {
    montrac_hardware::ModbusTcpClient client(host, port, 1, std::chrono::milliseconds(1000));
    client.connect();
    if (action == "read") {
      const std::vector<std::uint16_t> values = client.read_holding_registers(address, second);
      for (std::size_t i = 0; i < values.size(); ++i) {
        std::cout << "%MW" << address + i << " = " << values[i] << "\n";
      }
    } else if (action == "write" && args.size() == 4) {
      client.write_single_register(address, second);
      std::cout << "%MW" << address << " <- " << second << "\n";
    } else {
      return usage();
    }
  } catch (const montrac_hardware::ModbusError & error) {
    std::cerr << error.what() << "\n";
    return 1;
  }
  return 0;
}
