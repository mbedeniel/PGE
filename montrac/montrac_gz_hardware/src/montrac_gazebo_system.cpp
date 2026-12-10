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

#include "montrac_gz_hardware/montrac_gazebo_system.hpp"

#include <exception>
#include <stdexcept>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <montrac_hardware/devices.hpp>

#include "montrac_gz_hardware/rail_config_loader.hpp"

namespace montrac_gz_hardware
{

using montrac_hardware::DeviceKind;

bool MontracGazeboSystem::initSim(
  rclcpp::Node::SharedPtr & model_nh,
  std::map<std::string, sim::Entity> & /*joints*/,
  const hardware_interface::HardwareInfo & hardware_info,
  sim::EntityComponentManager & ecm,
  unsigned int /*update_rate*/)
{
  nh_ = model_nh;
  ecm_ = &ecm;
  const rclcpp::Logger logger = nh_->get_logger().get_child(hardware_info.name);

  const auto rail_file = hardware_info.hardware_parameters.find("rail_file");
  if (rail_file == hardware_info.hardware_parameters.end() || rail_file->second.empty()) {
    RCLCPP_ERROR(logger, "Hardware parameter rail_file is missing.");
    return false;
  }
  try {
    RailConfig config = load_rail_config(rail_file->second);
    // shuttle_count: simulate only the first shuttles of the rail file (fewer shuttles than on
    // the real conveyor, e.g. for a demonstration).
    const auto count = hardware_info.hardware_parameters.find("shuttle_count");
    if (count != hardware_info.hardware_parameters.end() && !count->second.empty()) {
      std::size_t used = 0;
      long n = -1;
      try {
        n = std::stol(count->second, &used);
      } catch (const std::exception &) {
        used = 0;
      }
      if (used != count->second.size() || n < 0 ||
        static_cast<std::size_t>(n) > config.shuttles.size())
      {
        throw std::invalid_argument(
                "shuttle_count must be between 0 and " + std::to_string(config.shuttles.size()));
      }
      config.shuttles.resize(static_cast<std::size_t>(n));
    }
    rail_ = std::make_unique<RailSimulation>(config);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(logger, "Rail file %s: %s", rail_file->second.c_str(), error.what());
    return false;
  }

  // Each GPIO of the description is bound to the simulated device of the same name.
  for (const auto & gpio : hardware_info.gpios) {
    DeviceKind kind;
    std::string error;
    if (!montrac_hardware::device_kind(gpio, kind, error)) {
      RCLCPP_ERROR(logger, "%s.", error.c_str());
      return false;
    }
    const std::string & name = gpio.name;
    try {
      switch (kind) {
        case DeviceKind::kStop:
          stops_.push_back({name + "/" + montrac_hardware::kRelease, rail_->stop_index(name)});
          break;
        case DeviceKind::kIndexer:
          indexers_.push_back({name + "/" + montrac_hardware::kEngage, rail_->indexer_index(name)});
          break;
        case DeviceKind::kSwitch: {
            const std::size_t index = rail_->switch_index(name);
            switches_.push_back({name + "/" + montrac_hardware::kDirection, index});
            switch_right_.push_back({name + "/" + montrac_hardware::kRight, index});
            switch_left_.push_back({name + "/" + montrac_hardware::kLeft, index});
            break;
          }
        case DeviceKind::kSensor:
          sensors_.push_back({name + "/" + montrac_hardware::kDetected, rail_->sensor_index(name)});
          break;
        case DeviceKind::kPlc:
          connected_.push_back(name + "/" + montrac_hardware::kConnected);
          break;
      }
    } catch (const std::out_of_range &) {
      RCLCPP_ERROR(
        logger, "GPIO '%s' is not in the rail file %s.", name.c_str(), rail_file->second.c_str());
      return false;
    }
  }

  shuttle_entities_.assign(rail_->shuttle_count(), sim::kNullEntity);
  shuttle_missing_reported_.assign(rail_->shuttle_count(), false);
  RCLCPP_INFO(
    logger, "Simulated conveyor: %zu stops, %zu indexers, %zu switches, %zu sensors, %zu shuttles.",
    stops_.size(), indexers_.size(), switches_.size(), sensors_.size(), rail_->shuttle_count());
  return true;
}

CallbackReturn MontracGazeboSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  if (!info_.joints.empty()) {
    RCLCPP_ERROR(get_logger(), "The Montrac has no joint; only GPIOs are expected.");
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type MontracGazeboSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  // Called once per controller update with the simulated time since the previous one: the
  // conveyor moves here, with the commands given by the previous update (as with the PLC).
  if (first_read_) {
    first_read_ = false;
  } else {
    rail_->step(period.seconds());
  }
  for (const auto & event : rail_->take_events()) {
    RCLCPP_WARN(nh_->get_logger(), "Montrac: %s.", event.c_str());
  }

  for (const auto & binding : stops_) {
    set_state(binding.interface, rail_->stop_release(binding.index));
  }
  for (const auto & binding : indexers_) {
    set_state(binding.interface, rail_->indexer_engage(binding.index));
  }
  for (const auto & binding : switch_right_) {
    set_state(binding.interface, rail_->switch_right(binding.index) ? 1.0 : 0.0);
  }
  for (const auto & binding : switch_left_) {
    set_state(binding.interface, rail_->switch_left(binding.index) ? 1.0 : 0.0);
  }
  for (const auto & binding : sensors_) {
    set_state(binding.interface, rail_->sensor_active(binding.index) ? 1.0 : 0.0);
  }
  for (const auto & name : connected_) {
    set_state(name, 1.0);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MontracGazeboSystem::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Called at every Gazebo step (before the physics) with the time since the last controller
  // update, not since the last write(): the conveyor is not advanced here (see read()). The
  // shuttle models are moved here because the world can only be changed before the physics.
  // Commands not yet given are NaN: the simulation then keeps the PLC defaults (stops closed,
  // indexers released, switches where they are).
  for (const auto & binding : stops_) {
    rail_->set_stop_release(binding.index, get_command<double>(binding.interface));
  }
  for (const auto & binding : indexers_) {
    rail_->set_indexer_engage(binding.index, get_command<double>(binding.interface));
  }
  for (const auto & binding : switches_) {
    rail_->set_switch_request(binding.index, get_command<double>(binding.interface));
  }

  move_shuttle_models();
  return hardware_interface::return_type::OK;
}

void MontracGazeboSystem::move_shuttle_models()
{
  for (std::size_t i = 0; i < rail_->shuttle_count(); ++i) {
    if (shuttle_entities_[i] == sim::kNullEntity) {
      // The models can be spawned after the conveyor: look for them until they are there.
      shuttle_entities_[i] = ecm_->EntityByComponents(
        sim::components::Name(rail_->shuttle_model(i)), sim::components::Model());
      if (shuttle_entities_[i] == sim::kNullEntity) {
        if (!shuttle_missing_reported_[i]) {
          RCLCPP_WARN(
            nh_->get_logger(), "Montrac: no model '%s' in the world yet; the shuttle is simulated "
            "but not shown.", rail_->shuttle_model(i).c_str());
          shuttle_missing_reported_[i] = true;
        }
        continue;
      }
      RCLCPP_INFO(nh_->get_logger(), "Montrac: model '%s' found.", rail_->shuttle_model(i).c_str());
    }
    const Pose pose = rail_->shuttle_pose(i);
    sim::Model(shuttle_entities_[i]).SetWorldPoseCmd(
      *ecm_, gz::math::Pose3d(pose.x, pose.y, pose.z, 0.0, 0.0, pose.yaw));
  }
}

}  // namespace montrac_gz_hardware

#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(
  montrac_gz_hardware::MontracGazeboSystem, gz_ros2_control::GazeboSimSystemInterface)
