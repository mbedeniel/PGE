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

#include "montrac_hardware/montrac_plc_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include "montrac_hardware/devices.hpp"

namespace montrac_hardware
{

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// Unsigned integer parameter; throws std::invalid_argument with the place of the error.
unsigned long parse_unsigned(const std::string & text, unsigned long max, const std::string & what)
{
  std::size_t used = 0;
  unsigned long value = 0;
  try {
    if (text.empty() || text[0] == '-') {throw std::invalid_argument("negative or empty");}
    value = std::stoul(text, &used, 10);
  } catch (const std::exception &) {
    used = 0;
  }
  if (used == 0 || used != text.size() || value > max) {
    throw std::invalid_argument(
            what + ": '" + text + "' is not an integer from 0 to " + std::to_string(max));
  }
  return value;
}

std::string find_param(
  const std::unordered_map<std::string, std::string> & params, const std::string & name,
  const std::string & what)
{
  const auto found = params.find(name);
  if (found == params.end()) {
    throw std::invalid_argument(what + ": parameter '" + name + "' is missing");
  }
  return found->second;
}

std::uint16_t register_param(
  const std::unordered_map<std::string, std::string> & params, const std::string & name,
  const std::string & what)
{
  return static_cast<std::uint16_t>(
    parse_unsigned(find_param(params, name, what), 65535, what + ", " + name));
}

}  // namespace

std::size_t MontracPlcSystem::slot_of(std::uint16_t address)
{
  const auto found = std::find(read_registers_.begin(), read_registers_.end(), address);
  if (found != read_registers_.end()) {
    return static_cast<std::size_t>(found - read_registers_.begin());
  }
  read_registers_.push_back(address);
  return read_registers_.size() - 1;
}

CallbackReturn MontracPlcSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  if (!info_.joints.empty()) {
    RCLCPP_ERROR(get_logger(), "The Montrac has no joint; only GPIOs are expected.");
    return CallbackReturn::ERROR;
  }

  try {
    const auto & hw = info_.hardware_parameters;
    const auto optional = [&hw](const std::string & name, const std::string & fallback) {
        const auto found = hw.find(name);
        return found == hw.end() ? fallback : found->second;
      };
    settings_.host = optional("plc_host", "");
    if (settings_.host.empty()) {
      throw std::invalid_argument(
              "plc_host is empty: give the address of the PLC at launch (plc_host:=...); it is "
              "on the platform wiki and is not stored in the repository");
    }
    settings_.port = static_cast<std::uint16_t>(
      parse_unsigned(optional("plc_port", "502"), 65535, "plc_port"));
    settings_.unit_id = static_cast<std::uint8_t>(
      parse_unsigned(optional("unit_id", "1"), 255, "unit_id"));
    settings_.poll_period = std::chrono::milliseconds(
      parse_unsigned(optional("poll_period_ms", "100"), 10000, "poll_period_ms"));
    settings_.timeout = std::chrono::milliseconds(
      parse_unsigned(optional("timeout_ms", "500"), 10000, "timeout_ms"));
    settings_.reconnect_period = std::chrono::milliseconds(
      parse_unsigned(optional("reconnect_period_ms", "1000"), 60000, "reconnect_period_ms"));
    request_repeat_s_ = static_cast<double>(
      parse_unsigned(optional("request_repeat_ms", "1000"), 60000, "request_repeat_ms")) / 1000.0;
    if (settings_.poll_period.count() == 0 || settings_.timeout.count() == 0) {
      throw std::invalid_argument("poll_period_ms and timeout_ms must be above 0");
    }

    for (const auto & gpio : info_.gpios) {
      DeviceKind kind;
      std::string error;
      if (!device_kind(gpio, kind, error)) {
        throw std::invalid_argument(error);
      }
      if (kind == DeviceKind::kPlc) {
        connected_states_.push_back(gpio.name + "/" + kConnected);
        continue;
      }
      // Every state interface reads one register.
      std::map<std::string, std::size_t> slots;
      for (const auto & state : gpio.state_interfaces) {
        const std::string name = gpio.name + "/" + state.name;
        const std::size_t slot = slot_of(register_param(state.parameters, "register", name));
        states_.push_back(StateBinding{name, slot});
        slots[state.name] = slot;
      }
      for (const auto & command : gpio.command_interfaces) {
        const std::string name = gpio.name + "/" + command.name;
        if (kind == DeviceKind::kSwitch) {
          SwitchOutput output;
          output.interface = name;
          output.right_address = register_param(command.parameters, "right_register", name);
          output.left_address = register_param(command.parameters, "left_register", name);
          output.right_slot = slots.at(kRight);
          output.left_slot = slots.at(kLeft);
          output.requested = kNaN;
          switches_.push_back(output);
        } else {
          LevelOutput output;
          output.interface = name;
          output.address = register_param(command.parameters, "register", name);
          output.slot = slots.at(command.name);   // read back in the state of the same name
          output.is_stop = kind == DeviceKind::kStop;
          levels_.push_back(output);
        }
      }
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "%s.", error.what());
    return CallbackReturn::ERROR;
  }

  values_.assign(read_registers_.size(), 0);
  writes_.reserve(levels_.size() + switches_.size());
  written_levels_.reserve(levels_.size());
  written_switches_.reserve(switches_.size());
  RCLCPP_INFO(
    get_logger(), "%zu outputs, %zu switches, %zu registers read every %ld ms.",
    levels_.size(), switches_.size(), read_registers_.size(),
    static_cast<long>(settings_.poll_period.count()));
  return CallbackReturn::SUCCESS;
}

CallbackReturn MontracPlcSystem::on_configure(const rclcpp_lifecycle::State &)
{
  link_ = std::make_unique<PlcLink>(
    settings_, read_registers_, 2 * (levels_.size() + switches_.size()));
  return CallbackReturn::SUCCESS;
}

CallbackReturn MontracPlcSystem::on_activate(const rclcpp_lifecycle::State &)
{
  try {
    link_->start();
  } catch (const ModbusError & error) {
    link_->close();
    RCLCPP_ERROR(get_logger(), "The PLC does not answer: %s.", error.what());
    return CallbackReturn::ERROR;
  }
  link_->try_read(values_, connected_, polls_);
  reported_connected_ = connected_;
  for (auto & output : levels_) {
    output.posted = false;
  }
  for (auto & output : switches_) {
    output.requested = kNaN;
  }
  RCLCPP_INFO(
    get_logger(), "Connected to the PLC at %s:%u.", settings_.host.c_str(),
    static_cast<unsigned>(settings_.port));
  return CallbackReturn::SUCCESS;
}

void MontracPlcSystem::apply_safe_state()
{
  if (!link_) {
    return;
  }
  link_->stop();
  std::size_t closed = 0;
  for (const auto & output : levels_) {
    if (!output.is_stop) {
      continue;
    }
    try {
      link_->write_now(output.address, 0);
      ++closed;
    } catch (const ModbusError & error) {
      // Most likely the PLC is unreachable: do not wait for a timeout on every stop.
      RCLCPP_ERROR(
        get_logger(), "Stops not closed from %s on: %s.", output.interface.c_str(), error.what());
      break;
    }
  }
  link_->close();
  RCLCPP_INFO(get_logger(), "Safe state: %zu stops closed, link closed.", closed);
}

CallbackReturn MontracPlcSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  apply_safe_state();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MontracPlcSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  link_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MontracPlcSystem::on_shutdown(const rclcpp_lifecycle::State & previous_state)
{
  if (previous_state.label() == "active") {
    apply_safe_state();
  }
  link_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MontracPlcSystem::on_error(const rclcpp_lifecycle::State &)
{
  if (link_) {
    link_->stop();
    link_->close();
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type MontracPlcSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // If the link thread holds the values, the previous ones are kept for this cycle.
  link_->try_read(values_, connected_, polls_);
  for (const auto & state : states_) {
    set_state(state.interface, static_cast<double>(values_[state.slot]));
  }
  for (const auto & name : connected_states_) {
    set_state(name, connected_ ? 1.0 : 0.0);
  }
  if (connected_ != reported_connected_) {   // logged on changes only
    reported_connected_ = connected_;
    if (connected_) {
      RCLCPP_INFO(get_logger(), "Link with the PLC restored.");
    } else {
      RCLCPP_ERROR(get_logger(), "Link with the PLC lost: %s.", link_->last_error().c_str());
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MontracPlcSystem::write(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  if (!connected_) {
    return hardware_interface::return_type::OK;   // values are stale; nothing is decided on them
  }
  writes_.clear();
  written_levels_.clear();
  written_switches_.clear();
  const double now = time.seconds();

  for (std::size_t i = 0; i < levels_.size(); ++i) {
    LevelOutput & output = levels_[i];
    const double command = get_command<double>(output.interface);
    if (!std::isfinite(command)) {
      continue;   // no command yet: the PLC keeps its value
    }
    const std::uint16_t wanted = command >= 0.5 ? 1 : 0;
    if (values_[output.slot] == wanted) {
      output.posted = false;
      continue;
    }
    // After a write, wait for a read made after it before writing again.
    if (output.posted && polls_ <= output.posted_at_poll + 1) {
      continue;
    }
    writes_.push_back(RegisterWrite{output.address, wanted});
    written_levels_.push_back(i);
  }

  for (std::size_t i = 0; i < switches_.size(); ++i) {
    SwitchOutput & output = switches_[i];
    const double command = get_command<double>(output.interface);
    if (!std::isfinite(command)) {
      output.requested = kNaN;
      continue;
    }
    const double direction = command >= 0.5 ? 1.0 : 0.0;
    const bool right = direction > 0.5;
    const bool on_right = values_[output.right_slot] != 0 && values_[output.left_slot] == 0;
    const bool on_left = values_[output.left_slot] != 0 && values_[output.right_slot] == 0;
    const bool in_position = right ? on_right : on_left;
    const bool changed = !(output.requested == direction);   // also true when requested is NaN
    const bool repeat = !in_position && request_repeat_s_ > 0.0 &&
      now - output.posted_s >= request_repeat_s_;
    if (changed && in_position) {
      output.requested = direction;   // already there: no pulse
      continue;
    }
    if (changed || repeat) {
      writes_.push_back(RegisterWrite{right ? output.right_address : output.left_address, 1});
      written_switches_.push_back(i);
    }
  }

  if (writes_.empty() || !link_->try_post(writes_)) {
    return hardware_interface::return_type::OK;   // if not posted, computed again next cycle
  }
  for (const std::size_t i : written_levels_) {
    levels_[i].posted = true;
    levels_[i].posted_at_poll = polls_;
  }
  for (const std::size_t i : written_switches_) {
    switches_[i].requested = get_command<double>(switches_[i].interface) >= 0.5 ? 1.0 : 0.0;
    switches_[i].posted_s = now;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace montrac_hardware

#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(montrac_hardware::MontracPlcSystem, hardware_interface::SystemInterface)
