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

#ifndef MONTRAC_GZ_HARDWARE__MONTRAC_GAZEBO_SYSTEM_HPP_
#define MONTRAC_GZ_HARDWARE__MONTRAC_GAZEBO_SYSTEM_HPP_

#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <gz_ros2_control/gz_system_interface.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>

#include "montrac_gz_hardware/rail_simulation.hpp"

namespace montrac_gz_hardware
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

/// Gazebo hardware system of the Montrac: the conveyor seen through the interfaces of the PLC.
/**
 * Loaded by the gz_ros2_control Gazebo plugin in place of montrac_hardware/MontracPlcSystem, with
 * the same GPIOs (ros2_control/montrac_io.xacro of montrac_description), so that the controllers
 * and everything above them are the same in simulation and on the real conveyor.
 *
 * The behaviour of the conveyor is computed by RailSimulation (no ROS, no Gazebo). read(), once
 * per controller update, advances it by the controller period and returns the sensors and the
 * switch positions; write() gives it the commands and moves the shuttle models of the world to
 * the simulated places. The simulation is not advanced in write(): gz_ros2_control calls write()
 * at every Gazebo step (1 ms), each time with the time since the last controller update, so
 * adding up those periods made the shuttles about ten times too fast (step 1 ms, update 50 Hz
 * at the time).
 *
 * GPIOs, recognised by their interfaces:
 *   stop      command and state "release"   (1 let pass, 0 stop)
 *   indexer   command and state "engage"    (1 engaged)
 *   switch    command "direction" (1 right, 0 left), states "right" and "left"
 *   sensor    state "detected"
 *   plc       state "connected" (always 1 here)
 *
 * Hardware parameters: rail_file, the rail, devices and shuttles (montrac_right_rail.yaml);
 * shuttle_count (optional), to simulate only the first shuttles of that file.
 */
class MontracGazeboSystem : public gz_ros2_control::GazeboSimSystemInterface
{
public:
  bool initSim(
    rclcpp::Node::SharedPtr & model_nh,
    std::map<std::string, sim::Entity> & joints,
    const hardware_interface::HardwareInfo & hardware_info,
    sim::EntityComponentManager & ecm,
    unsigned int update_rate) override;

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Binding
  {
    std::string interface;   // "<gpio>/<interface>"
    std::size_t index{0};    // device in the simulation
  };

  void move_shuttle_models();

  std::unique_ptr<RailSimulation> rail_;
  bool first_read_{true};  // the first period counts from the start of Gazebo: not simulated
  sim::EntityComponentManager * ecm_{nullptr};
  std::vector<sim::Entity> shuttle_entities_;
  std::vector<bool> shuttle_missing_reported_;

  std::vector<Binding> stops_;
  std::vector<Binding> indexers_;
  std::vector<Binding> switches_;       // direction command
  std::vector<Binding> switch_right_;
  std::vector<Binding> switch_left_;
  std::vector<Binding> sensors_;
  std::vector<std::string> connected_;  // "plc/connected"
};

}  // namespace montrac_gz_hardware

#endif  // MONTRAC_GZ_HARDWARE__MONTRAC_GAZEBO_SYSTEM_HPP_
