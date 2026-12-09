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

#ifndef MONTRAC_GZ_HARDWARE__RAIL_SIMULATION_HPP_
#define MONTRAC_GZ_HARDWARE__RAIL_SIMULATION_HPP_

#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include "montrac_gz_hardware/rail_config.hpp"

namespace montrac_gz_hardware
{

/// Pose of a shuttle in the Gazebo world.
struct Pose
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};
};

/// Polyline parametrised by the distance along it. The heading is interpolated between the
/// tangents at the points, so that a shuttle turns smoothly in curves.
class Polyline
{
public:
  explicit Polyline(std::vector<Point> points);

  double length() const {return cumulative_.back();}
  Point point_at(double s) const;
  double yaw_at(double s) const;

private:
  std::size_t edge_at(double s) const;

  std::vector<Point> points_;
  std::vector<double> cumulative_;   // distance from the first point to each point
  std::vector<double> vertex_yaw_;   // tangent heading at each point
};

/// Behaviour of the conveyor as the PLC sees it, without ROS and without Gazebo.
///
/// Inputs are the PLC outputs: stops (release), indexers (engage) and switch requests. Outputs are
/// the PLC inputs: presence sensors and switch position feedback. Shuttles have no identity and no
/// command of their own, as on the real conveyor: they move as long as nothing blocks them.
///
/// - A closed stop holds a shuttle whose reference point reaches it. Stops are closed until a
///   command opens them, as on the PLC (value 0 by default).
/// - An engaged indexer holds a shuttle that is in its zone.
/// - A shuttle keeps min_gap_m behind the shuttle ahead (on-board proximity detection).
/// - A switch request starts a rotation of switch_time_s; during it, both position feedbacks are
///   0. A switch that turns under a shuttle derails it, and so does a converging switch reached
///   from the branch it is not set to. A derailed shuttle stays where it is. With
///   switch_interlock, a switch does not start turning while a shuttle is on it.
class RailSimulation
{
public:
  /// Checks the configuration and throws std::invalid_argument with the reason if it is wrong.
  explicit RailSimulation(const RailConfig & config);

  // Commands. NaN means "no command yet": closed stop, released indexer, no switch request.
  void set_stop_release(std::size_t stop, double value);
  void set_indexer_engage(std::size_t indexer, double value);
  void set_switch_request(std::size_t switch_index, double value);  // 1 right, 0 left

  /// Advances the conveyor by dt seconds.
  void step(double dt);

  // States, as the PLC reads them.
  bool sensor_active(std::size_t sensor) const {return sensor_active_.at(sensor);}
  bool switch_right(std::size_t switch_index) const;
  bool switch_left(std::size_t switch_index) const;
  double stop_release(std::size_t stop) const;
  double indexer_engage(std::size_t indexer) const;

  // Shuttles.
  std::size_t shuttle_count() const {return shuttles_.size();}
  const std::string & shuttle_model(std::size_t shuttle) const {return shuttles_.at(shuttle).model;}
  Pose shuttle_pose(std::size_t shuttle) const;
  bool shuttle_derailed(std::size_t shuttle) const {return shuttles_.at(shuttle).derailed;}
  const std::string & shuttle_segment(std::size_t shuttle) const;
  double shuttle_distance(std::size_t shuttle) const {return shuttles_.at(shuttle).s;}

  // Name lookups; they throw std::out_of_range for an unknown name.
  std::size_t sensor_index(const std::string & name) const {return sensor_by_name_.at(name);}
  std::size_t stop_index(const std::string & name) const {return stop_by_name_.at(name);}
  std::size_t indexer_index(const std::string & name) const {return indexer_by_name_.at(name);}
  std::size_t switch_index(const std::string & name) const {return switch_by_name_.at(name);}
  std::size_t sensor_count() const {return sensors_.size();}
  std::size_t stop_count() const {return stops_.size();}
  std::size_t indexer_count() const {return indexers_.size();}
  std::size_t switch_count() const {return switches_.size();}
  const std::string & sensor_name(std::size_t i) const {return sensors_.at(i).name;}
  const std::string & stop_name(std::size_t i) const {return stops_.at(i).name;}
  const std::string & indexer_name(std::size_t i) const {return indexers_.at(i).name;}
  const std::string & switch_name(std::size_t i) const {return switches_.at(i).name;}

  /// Messages about derailments since the last call (for the log; empty most of the time).
  std::vector<std::string> take_events();

private:
  enum class Side {kLeft, kRight, kMoving};
  enum class Exit {kNext, kDiverging, kConverging};

  struct Segment
  {
    std::string name;
    Polyline path;
    Exit exit{Exit::kNext};
    int next{-1};
    int switch_index{-1};
    Side required{Side::kLeft};
    std::vector<int> successors;     // every segment that can follow, whatever the switches
    std::vector<int> predecessors;
  };

  struct Switch
  {
    std::string name;
    bool converging{false};
    int right_connector{-1};
    int left_connector{-1};
    Side position{Side::kLeft};   // kMoving while turning
    Side target{Side::kLeft};
    double remaining_s{0.0};
    double request{0.0};
    bool has_request{false};
  };

  struct Located
  {
    std::string name;
    int segment{-1};
    double s{0.0};
    double size{0.0};   // radius of a sensor, zone of an indexer
    double command{0.0};
    bool has_command{false};
  };

  struct Shuttle
  {
    std::string model;
    int segment{-1};
    double s{0.0};
    bool derailed{false};
  };

  int segment_by_name(const std::string & name, const std::string & context) const;
  static Side side_from_string(const std::string & side, const std::string & context);
  Located locate(
    const std::string & name, const std::string & segment, double s_ratio, double size,
    const std::string & kind) const;

  void update_switches(double dt);
  void derail_shuttles_on(const Switch & sw);
  bool occupies(const Shuttle & shuttle, const Switch & sw) const;
  bool occupied(const Switch & sw) const;
  bool held_by_indexer(const Shuttle & shuttle) const;
  double free_distance(std::size_t shuttle_index, double wanted) const;
  void advance(Shuttle & shuttle, double distance);
  void update_sensors();
  double distance_along_rail(int seg_a, double s_a, int seg_b, double s_b) const;

  /// Next segment after `segment` with the switches as they are now; -1 if the shuttle derails.
  int next_segment(int segment) const;

  RailConfig config_;
  std::vector<Segment> segments_;
  std::vector<Switch> switches_;
  std::vector<Located> sensors_;
  std::vector<Located> stops_;
  std::vector<Located> indexers_;
  std::vector<Shuttle> shuttles_;
  std::vector<bool> sensor_active_;
  std::vector<double> moves_;   // distance each shuttle moves in the current step
  std::vector<std::string> events_;
  std::map<std::string, std::size_t> sensor_by_name_;
  std::map<std::string, std::size_t> stop_by_name_;
  std::map<std::string, std::size_t> indexer_by_name_;
  std::map<std::string, std::size_t> switch_by_name_;
};

}  // namespace montrac_gz_hardware

#endif  // MONTRAC_GZ_HARDWARE__RAIL_SIMULATION_HPP_
