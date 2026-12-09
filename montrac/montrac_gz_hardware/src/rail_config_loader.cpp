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

#include "montrac_gz_hardware/rail_config_loader.hpp"

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace montrac_gz_hardware
{

namespace
{

const YAML::Node child(const YAML::Node & node, const std::string & key, const std::string & context)
{
  const YAML::Node value = node[key];
  if (!value) {
    throw std::invalid_argument(context + ": '" + key + "' is missing");
  }
  return value;
}

template<typename T>
T get(const YAML::Node & node, const std::string & key, const std::string & context)
{
  try {
    return child(node, key, context).as<T>();
  } catch (const YAML::Exception & error) {
    throw std::invalid_argument(context + ": '" + key + "' is not valid (" + error.what() + ")");
  }
}

template<typename T>
T get_or(const YAML::Node & node, const std::string & key, const std::string & context, T fallback)
{
  if (!node[key]) {
    return fallback;
  }
  return get<T>(node, key, context);
}

const YAML::Node map_of(const YAML::Node & root, const std::string & key)
{
  const YAML::Node node = root[key];
  if (!node || !node.IsMap()) {
    throw std::invalid_argument("'" + key + "' must be a map of names");
  }
  return node;
}

}  // namespace

RailConfig load_rail_config(const std::string & yaml_path)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path);
  } catch (const YAML::Exception & error) {
    throw std::invalid_argument(yaml_path + ": " + error.what());
  }
  const std::filesystem::path directory = std::filesystem::path(yaml_path).parent_path();
  RailConfig config;

  const YAML::Node calibration = child(root, "calibration", yaml_path);
  const std::string calibration_context = yaml_path + ", calibration";
  config.calibration.a = get<double>(calibration, "a", calibration_context);
  config.calibration.b = get<double>(calibration, "b", calibration_context);
  config.calibration.tx = get<double>(calibration, "tx", calibration_context);
  config.calibration.c = get<double>(calibration, "c", calibration_context);
  config.calibration.d = get<double>(calibration, "d", calibration_context);
  config.calibration.ty = get<double>(calibration, "ty", calibration_context);
  config.calibration.z_offset = get_or<double>(calibration, "z_offset", calibration_context, 0.0);

  const YAML::Node motion = child(root, "motion", yaml_path);
  const std::string motion_context = yaml_path + ", motion";
  config.motion.speed_mps = get<double>(motion, "speed_mps", motion_context);
  config.motion.min_gap_m = get<double>(motion, "min_gap_m", motion_context);
  config.motion.body_length_m = get<double>(motion, "body_length_m", motion_context);
  config.motion.switch_time_s = get<double>(motion, "switch_time_s", motion_context);
  config.motion.switch_interlock = get_or<bool>(motion, "switch_interlock", motion_context, false);

  for (const auto & item : map_of(root, "segments")) {
    SegmentConfig segment;
    segment.name = item.first.as<std::string>();
    const std::string context = yaml_path + ", segment " + segment.name;
    const std::filesystem::path csv_path = directory / get<std::string>(item.second, "csv", context);
    std::ifstream csv(csv_path);
    if (!csv) {
      throw std::invalid_argument(context + ": cannot open " + csv_path.string());
    }
    segment.points = read_segment_points(csv, csv_path.string());
    segment.next = get_or<std::string>(item.second, "next", context, "");
    segment.switch_name = get_or<std::string>(item.second, "switch", context, "");
    segment.required_position = get_or<std::string>(item.second, "position", context, "");
    config.segments.push_back(segment);
  }

  for (const auto & item : map_of(root, "switches")) {
    SwitchConfig sw;
    sw.name = item.first.as<std::string>();
    const std::string context = yaml_path + ", switch " + sw.name;
    const std::string type = get<std::string>(item.second, "type", context);
    if (type != "diverging" && type != "converging") {
      throw std::invalid_argument(context + ": type must be 'diverging' or 'converging'");
    }
    sw.converging = type == "converging";
    sw.right_connector = get<std::string>(item.second, "right", context);
    sw.left_connector = get<std::string>(item.second, "left", context);
    sw.initial_position = get_or<std::string>(item.second, "initial", context, "left");
    config.switches.push_back(sw);
  }

  for (const auto & item : map_of(root, "sensors")) {
    SensorConfig sensor;
    sensor.name = item.first.as<std::string>();
    const std::string context = yaml_path + ", sensor " + sensor.name;
    sensor.segment = get<std::string>(item.second, "segment", context);
    sensor.s_ratio = get<double>(item.second, "s_ratio", context);
    sensor.radius_m = get_or<double>(item.second, "radius_m", context, sensor.radius_m);
    config.sensors.push_back(sensor);
  }

  for (const auto & item : map_of(root, "stops")) {
    StopConfig stop;
    stop.name = item.first.as<std::string>();
    const std::string context = yaml_path + ", stop " + stop.name;
    stop.segment = get<std::string>(item.second, "segment", context);
    stop.s_ratio = get<double>(item.second, "s_ratio", context);
    config.stops.push_back(stop);
  }

  for (const auto & item : map_of(root, "indexers")) {
    IndexerConfig indexer;
    indexer.name = item.first.as<std::string>();
    const std::string context = yaml_path + ", indexer " + indexer.name;
    indexer.segment = get<std::string>(item.second, "segment", context);
    indexer.s_ratio = get<double>(item.second, "s_ratio", context);
    indexer.zone_m = get_or<double>(item.second, "zone_m", context, indexer.zone_m);
    config.indexers.push_back(indexer);
  }

  const YAML::Node shuttles = root["shuttles"];
  if (!shuttles || !shuttles.IsSequence()) {
    throw std::invalid_argument(yaml_path + ": 'shuttles' must be a list");
  }
  for (std::size_t i = 0; i < shuttles.size(); ++i) {
    const std::string context = yaml_path + ", shuttle " + std::to_string(i + 1);
    ShuttleConfig shuttle;
    shuttle.model = get<std::string>(shuttles[i], "model", context);
    shuttle.segment = get<std::string>(shuttles[i], "segment", context);
    shuttle.s_ratio = get<double>(shuttles[i], "s_ratio", context);
    config.shuttles.push_back(shuttle);
  }
  return config;
}

}  // namespace montrac_gz_hardware
