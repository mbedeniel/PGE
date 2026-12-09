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

#ifndef MONTRAC_HARDWARE__DEVICES_HPP_
#define MONTRAC_HARDWARE__DEVICES_HPP_

#include <algorithm>
#include <string>
#include <vector>

#include <hardware_interface/hardware_info.hpp>

namespace montrac_hardware
{

// Interface names of the Montrac GPIOs (montrac_description/ros2_control/montrac_io.xacro).
constexpr char kRelease[] = "release";      // stop: 1 let the shuttle pass, 0 stop it
constexpr char kEngage[] = "engage";        // indexer: 1 engaged
constexpr char kDirection[] = "direction";  // switch request: 1 right, 0 left
constexpr char kRight[] = "right";          // switch position feedback (DiD)
constexpr char kLeft[] = "left";            // switch position feedback (DiG)
constexpr char kDetected[] = "detected";    // presence sensor
constexpr char kConnected[] = "connected";  // link with the PLC

enum class DeviceKind {kStop, kIndexer, kSwitch, kSensor, kPlc};

inline std::vector<std::string> interface_names(
  const std::vector<hardware_interface::InterfaceInfo> & interfaces)
{
  std::vector<std::string> names;
  for (const auto & interface : interfaces) {
    names.push_back(interface.name);
  }
  std::sort(names.begin(), names.end());
  return names;
}

/// Kind of a Montrac GPIO, recognised by its interfaces. Returns false, with the reason in
/// `error`, if the interfaces are not exactly those of one kind:
///   stop     command and state "release"
///   indexer  command and state "engage"
///   switch   command "direction", states "left" and "right"
///   sensor   state "detected"
///   plc      state "connected"
/// The same check runs in the real and in the Gazebo hardware systems, so that both accept
/// exactly the same description.
inline bool device_kind(
  const hardware_interface::ComponentInfo & gpio, DeviceKind & kind, std::string & error)
{
  using Names = std::vector<std::string>;
  const Names commands = interface_names(gpio.command_interfaces);
  const Names states = interface_names(gpio.state_interfaces);
  if (commands == Names{kRelease} && states == Names{kRelease}) {
    kind = DeviceKind::kStop;
  } else if (commands == Names{kEngage} && states == Names{kEngage}) {
    kind = DeviceKind::kIndexer;
  } else if (commands == Names{kDirection} && states == Names{kLeft, kRight}) {
    kind = DeviceKind::kSwitch;
  } else if (commands.empty() && states == Names{kDetected}) {
    kind = DeviceKind::kSensor;
  } else if (commands.empty() && states == Names{kConnected}) {
    kind = DeviceKind::kPlc;
  } else {
    error = "GPIO '" + gpio.name + "' has interfaces of no Montrac device: a stop has the command "
      "and state 'release', an indexer 'engage', a switch the command 'direction' and the states "
      "'right' and 'left', a sensor the state 'detected', the PLC the state 'connected'";
    return false;
  }
  return true;
}

}  // namespace montrac_hardware

#endif  // MONTRAC_HARDWARE__DEVICES_HPP_
