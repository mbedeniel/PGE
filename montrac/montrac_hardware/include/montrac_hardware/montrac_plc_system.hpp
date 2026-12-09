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

#ifndef MONTRAC_HARDWARE__MONTRAC_PLC_SYSTEM_HPP_
#define MONTRAC_HARDWARE__MONTRAC_PLC_SYSTEM_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "montrac_hardware/plc_link.hpp"

namespace montrac_hardware
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

/// ros2_control hardware system of the real Montrac: the PLC of the conveyor through Modbus TCP.
/**
 * The driver only moves values between ros2_control interfaces and PLC registers; how the
 * shuttles are routed is decided above it (shuttle supervision, through the GPIO controller).
 *
 * GPIOs (montrac_description/ros2_control/montrac_io.xacro), each interface with the parameter
 * `register` (PLC holding register, %MW number):
 *   stop      command and state "release"   written / read back as 0 or 1
 *   indexer   command and state "engage"    written / read back as 0 or 1
 *   sensor    state "detected"
 *   switch    states "right" and "left" (position feedback), command "direction" with the
 *             parameters right_register and left_register: the two request registers of the PLC
 *   plc       state "connected": 1 while the PLC answers, computed here
 *
 * Writes: a stop or indexer register is written when the command differs from the value read
 * back, then not again before the next read. A switch request is a pulse: 1 written to the
 * register of the requested side when the direction command changes, and again every
 * request_repeat_ms while the position feedback does not confirm it (the PLC program clears the
 * request register itself). Nothing is written before a controller gives a command.
 *
 * Life cycle: on_activate connects and reads every register once (error if the PLC does not
 * answer); on_deactivate closes every stop (safe state: shuttles wait at the next stop), then
 * closes the link. read() and write() never block: the exchanges run in a thread of PlcLink.
 *
 * Hardware parameters: plc_host (required, no default), plc_port (502), unit_id (1),
 * poll_period_ms (100), timeout_ms (500), reconnect_period_ms (1000), request_repeat_ms (1000).
 */
class MontracPlcSystem : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct StateBinding
  {
    std::string interface;
    std::size_t slot{0};   // index in read_registers_
  };

  struct LevelOutput   // stop or indexer
  {
    std::string interface;
    std::uint16_t address{0};
    std::size_t slot{0};   // read-back register
    bool is_stop{false};
    bool posted{false};
    std::uint64_t posted_at_poll{0};
  };

  struct SwitchOutput
  {
    std::string interface;
    std::uint16_t right_address{0};
    std::uint16_t left_address{0};
    std::size_t right_slot{0};
    std::size_t left_slot{0};
    double requested{0.0};   // last direction handled; NaN: none
    double posted_s{0.0};    // time of the last pulse (time argument of write())
  };

  std::size_t slot_of(std::uint16_t address);
  void apply_safe_state();

  LinkSettings settings_;
  double request_repeat_s_{1.0};
  std::unique_ptr<PlcLink> link_;

  std::vector<std::uint16_t> read_registers_;
  std::vector<std::uint16_t> values_;
  std::vector<StateBinding> states_;
  std::vector<std::string> connected_states_;
  std::vector<LevelOutput> levels_;
  std::vector<SwitchOutput> switches_;

  std::vector<RegisterWrite> writes_;
  std::vector<std::size_t> written_levels_;
  std::vector<std::size_t> written_switches_;
  bool connected_{false};
  bool reported_connected_{false};
  std::uint64_t polls_{0};
};

}  // namespace montrac_hardware

#endif  // MONTRAC_HARDWARE__MONTRAC_PLC_SYSTEM_HPP_
