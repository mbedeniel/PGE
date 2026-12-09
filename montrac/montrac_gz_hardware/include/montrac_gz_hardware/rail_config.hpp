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

#ifndef MONTRAC_GZ_HARDWARE__RAIL_CONFIG_HPP_
#define MONTRAC_GZ_HARDWARE__RAIL_CONFIG_HPP_

#include <string>
#include <vector>

namespace montrac_gz_hardware
{

/// Point of the rail geometry, in the frame of the CSV files (metres).
struct Point
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

/// Rail coordinates to Gazebo world: x' = a x + b y + tx, y' = c x + d y + ty, z' = z + z_offset.
/// The CSV points come from a drawing; this affine map is the calibration of the digital twin.
struct Calibration
{
  double a{1.0};
  double b{0.0};
  double tx{0.0};
  double c{0.0};
  double d{1.0};
  double ty{0.0};
  double z_offset{0.0};
};

/// One-way rail segment. A shuttle runs from the first point to the last one.
/// At the end, the shuttle goes on to `next`, or through the switch `switch_name`:
///  - switch_name set, required_position empty: diverging switch, the next segment is the
///    connector of the switch on the side it is set to;
///  - switch_name and required_position set: converging switch, entered from the `required_position`
///    branch; the shuttle passes only if the switch is set to that side, otherwise it derails.
struct SegmentConfig
{
  std::string name;
  std::vector<Point> points;
  std::string next;
  std::string switch_name;
  std::string required_position;  // "right", "left" or empty
};

/// Switch: diverging (one way in, two ways out) or converging (two ways in, one way out).
/// The connectors are the short segments of the switch itself, one per side.
struct SwitchConfig
{
  std::string name;
  bool converging{false};
  std::string right_connector;
  std::string left_connector;
  std::string initial_position{"left"};  // "right" or "left"
};

/// Binary presence sensor: active while a shuttle reference point is within radius_m of it,
/// measured along the rail.
struct SensorConfig
{
  std::string name;
  std::string segment;
  double s_ratio{0.0};
  double radius_m{0.05};
};

/// Stop: while closed, a shuttle arriving at it waits there.
struct StopConfig
{
  std::string name;
  std::string segment;
  double s_ratio{0.0};
};

/// Indexer of a station: while engaged, a shuttle within zone_m of it cannot move.
struct IndexerConfig
{
  std::string name;
  std::string segment;
  double s_ratio{0.0};
  double zone_m{0.05};
};

/// Shuttle and its initial place on the rail.
struct ShuttleConfig
{
  std::string model;     // Gazebo model moved by the simulation
  std::string segment;
  double s_ratio{0.0};
};

/// Motion parameters. All of them still have to be measured on the real conveyor.
struct MotionConfig
{
  double speed_mps{0.2};        // shuttle speed
  double min_gap_m{0.40};       // distance kept between the reference points of two shuttles
  double body_length_m{0.30};   // length of a shuttle behind its reference point
  double switch_time_s{1.0};    // time for a switch to turn
  // true: a switch does not start turning while a shuttle is on it (as a PLC that protects its
  // switches would do); the request waits until the switch is clear. false: it turns and derails
  // the shuttle.
  bool switch_interlock{false};
};

struct RailConfig
{
  Calibration calibration;
  MotionConfig motion;
  std::vector<SegmentConfig> segments;
  std::vector<SwitchConfig> switches;
  std::vector<SensorConfig> sensors;
  std::vector<StopConfig> stops;
  std::vector<IndexerConfig> indexers;
  std::vector<ShuttleConfig> shuttles;
};

}  // namespace montrac_gz_hardware

#endif  // MONTRAC_GZ_HARDWARE__RAIL_CONFIG_HPP_
