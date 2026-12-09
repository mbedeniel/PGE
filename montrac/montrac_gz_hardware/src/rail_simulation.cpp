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

#include "montrac_gz_hardware/rail_simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace montrac_gz_hardware
{

namespace
{

constexpr double kEpsilon = 1e-9;
constexpr double kInfinity = std::numeric_limits<double>::infinity();

double wrap_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

bool is_set(double value)
{
  return std::isfinite(value) && value >= 0.5;
}

template<typename T>
void add_unique(std::map<std::string, std::size_t> & names, const T & items, const std::string & kind)
{
  for (std::size_t i = 0; i < items.size(); ++i) {
    if (!names.emplace(items[i].name, i).second) {
      throw std::invalid_argument(kind + " '" + items[i].name + "' is defined twice");
    }
  }
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Polyline

Polyline::Polyline(std::vector<Point> points)
: points_(std::move(points))
{
  if (points_.size() < 2) {
    throw std::invalid_argument("a rail segment needs at least two points");
  }
  cumulative_.reserve(points_.size());
  cumulative_.push_back(0.0);
  for (std::size_t i = 1; i < points_.size(); ++i) {
    const double dx = points_[i].x - points_[i - 1].x;
    const double dy = points_[i].y - points_[i - 1].y;
    const double dz = points_[i].z - points_[i - 1].z;
    cumulative_.push_back(cumulative_.back() + std::sqrt(dx * dx + dy * dy + dz * dz));
  }
  if (length() <= kEpsilon) {
    throw std::invalid_argument("a rail segment has zero length");
  }

  // Heading of each edge; an edge of zero length takes the heading of the edge before it.
  const std::size_t edges = points_.size() - 1;
  std::vector<double> edge_yaw(edges, 0.0);
  std::vector<bool> edge_valid(edges, false);
  for (std::size_t i = 0; i < edges; ++i) {
    const double dx = points_[i + 1].x - points_[i].x;
    const double dy = points_[i + 1].y - points_[i].y;
    if (std::hypot(dx, dy) > kEpsilon) {
      edge_yaw[i] = std::atan2(dy, dx);
      edge_valid[i] = true;
    }
  }
  for (std::size_t i = 1; i < edges; ++i) {
    if (!edge_valid[i]) {edge_yaw[i] = edge_yaw[i - 1];}
  }
  for (std::size_t i = edges - 1; i-- > 0; ) {
    if (!edge_valid[i] && edge_valid[i + 1]) {edge_yaw[i] = edge_yaw[i + 1];}
  }

  // Tangent at a point: mean direction of the two edges around it.
  vertex_yaw_.resize(points_.size());
  vertex_yaw_.front() = edge_yaw.front();
  vertex_yaw_.back() = edge_yaw.back();
  for (std::size_t i = 1; i + 1 < points_.size(); ++i) {
    const double cx = std::cos(edge_yaw[i - 1]) + std::cos(edge_yaw[i]);
    const double cy = std::sin(edge_yaw[i - 1]) + std::sin(edge_yaw[i]);
    vertex_yaw_[i] = std::hypot(cx, cy) > kEpsilon ? std::atan2(cy, cx) : edge_yaw[i];
  }
}

std::size_t Polyline::edge_at(double s) const
{
  const auto upper = std::upper_bound(cumulative_.begin(), cumulative_.end(), s);
  std::size_t index = upper == cumulative_.begin() ? 0 :
    static_cast<std::size_t>(upper - cumulative_.begin()) - 1;
  return std::min(index, points_.size() - 2);
}

Point Polyline::point_at(double s) const
{
  s = std::clamp(s, 0.0, length());
  const std::size_t i = edge_at(s);
  const double span = cumulative_[i + 1] - cumulative_[i];
  const double f = span > kEpsilon ? (s - cumulative_[i]) / span : 0.0;
  return Point{
    points_[i].x + f * (points_[i + 1].x - points_[i].x),
    points_[i].y + f * (points_[i + 1].y - points_[i].y),
    points_[i].z + f * (points_[i + 1].z - points_[i].z)};
}

double Polyline::yaw_at(double s) const
{
  s = std::clamp(s, 0.0, length());
  const std::size_t i = edge_at(s);
  const double span = cumulative_[i + 1] - cumulative_[i];
  const double f = span > kEpsilon ? (s - cumulative_[i]) / span : 0.0;
  return wrap_angle(
    vertex_yaw_[i] + f * wrap_angle(vertex_yaw_[i + 1] - vertex_yaw_[i]));
}

// ---------------------------------------------------------------------------------------------
// Construction and checks

RailSimulation::Side RailSimulation::side_from_string(
  const std::string & side, const std::string & context)
{
  if (side == "right") {return Side::kRight;}
  if (side == "left") {return Side::kLeft;}
  throw std::invalid_argument(context + ": side must be 'right' or 'left', not '" + side + "'");
}

int RailSimulation::segment_by_name(const std::string & name, const std::string & context) const
{
  for (std::size_t i = 0; i < segments_.size(); ++i) {
    if (segments_[i].name == name) {return static_cast<int>(i);}
  }
  throw std::invalid_argument(context + ": unknown segment '" + name + "'");
}

RailSimulation::Located RailSimulation::locate(
  const std::string & name, const std::string & segment, double s_ratio, double size,
  const std::string & kind) const
{
  const std::string context = kind + " '" + name + "'";
  if (!(s_ratio >= 0.0 && s_ratio <= 1.0)) {
    throw std::invalid_argument(context + ": s_ratio must be between 0 and 1");
  }
  if (!(size >= 0.0)) {
    throw std::invalid_argument(context + ": size must be positive");
  }
  Located located;
  located.name = name;
  located.segment = segment_by_name(segment, context);
  located.s = s_ratio * segments_[static_cast<std::size_t>(located.segment)].path.length();
  located.size = size;
  return located;
}

RailSimulation::RailSimulation(const RailConfig & config)
: config_(config)
{
  const MotionConfig & motion = config_.motion;
  if (!(motion.speed_mps > 0.0) || !(motion.min_gap_m >= 0.0) || !(motion.body_length_m >= 0.0) ||
    !(motion.switch_time_s >= 0.0))
  {
    throw std::invalid_argument(
            "motion: speed must be positive, gap, body length and switch time not negative");
  }
  if (config_.segments.empty()) {
    throw std::invalid_argument("the rail has no segment");
  }

  // The segments are built in the world frame, so that every distance is in metres of the world.
  const Calibration & c = config_.calibration;
  std::map<std::string, std::size_t> names;
  add_unique(names, config_.segments, "segment");
  for (const auto & segment : config_.segments) {
    std::vector<Point> world_points;
    world_points.reserve(segment.points.size());
    for (const Point & p : segment.points) {
      world_points.push_back(
        Point{c.a * p.x + c.b * p.y + c.tx, c.c * p.x + c.d * p.y + c.ty, p.z + c.z_offset});
    }
    try {
      segments_.push_back(Segment{segment.name, Polyline(std::move(world_points)), Exit::kNext, -1,
          -1, Side::kLeft, {}, {}});
    } catch (const std::invalid_argument & error) {
      throw std::invalid_argument("segment '" + segment.name + "': " + error.what());
    }
  }

  names.clear();
  add_unique(names, config_.switches, "switch");
  for (const auto & sw_config : config_.switches) {
    const std::string context = "switch '" + sw_config.name + "'";
    Switch sw;
    sw.name = sw_config.name;
    sw.converging = sw_config.converging;
    sw.right_connector = segment_by_name(sw_config.right_connector, context);
    sw.left_connector = segment_by_name(sw_config.left_connector, context);
    sw.position = side_from_string(sw_config.initial_position, context);
    sw.target = sw.position;
    switch_by_name_[sw.name] = switches_.size();
    switches_.push_back(sw);
  }

  // Exit of each segment.
  for (std::size_t i = 0; i < segments_.size(); ++i) {
    const SegmentConfig & segment_config = config_.segments[i];
    Segment & segment = segments_[i];
    const std::string context = "segment '" + segment.name + "'";
    if (!segment_config.next.empty()) {
      if (!segment_config.switch_name.empty()) {
        throw std::invalid_argument(context + ": give either next or switch, not both");
      }
      segment.exit = Exit::kNext;
      segment.next = segment_by_name(segment_config.next, context);
      segment.successors = {segment.next};
    } else if (!segment_config.switch_name.empty()) {
      const auto found = switch_by_name_.find(segment_config.switch_name);
      if (found == switch_by_name_.end()) {
        throw std::invalid_argument(context + ": unknown switch '" + segment_config.switch_name + "'");
      }
      segment.switch_index = static_cast<int>(found->second);
      const Switch & sw = switches_[found->second];
      if (segment_config.required_position.empty()) {
        if (sw.converging) {
          throw std::invalid_argument(
                  context + ": switch '" + sw.name + "' is converging, give the branch (position)");
        }
        segment.exit = Exit::kDiverging;
        segment.successors = {sw.right_connector, sw.left_connector};
      } else {
        if (!sw.converging) {
          throw std::invalid_argument(
                  context + ": switch '" + sw.name + "' is diverging, it takes no position");
        }
        segment.exit = Exit::kConverging;
        segment.required = side_from_string(segment_config.required_position, context);
        segment.successors = {
          segment.required == Side::kRight ? sw.right_connector : sw.left_connector};
      }
    } else {
      throw std::invalid_argument(context + ": no exit (next or switch)");
    }
  }
  for (std::size_t i = 0; i < segments_.size(); ++i) {
    for (const int next : segments_[i].successors) {
      segments_[static_cast<std::size_t>(next)].predecessors.push_back(static_cast<int>(i));
    }
  }

  // Devices.
  add_unique(sensor_by_name_, config_.sensors, "sensor");
  for (const auto & sensor : config_.sensors) {
    sensors_.push_back(locate(sensor.name, sensor.segment, sensor.s_ratio, sensor.radius_m, "sensor"));
  }
  add_unique(stop_by_name_, config_.stops, "stop");
  for (const auto & stop : config_.stops) {
    stops_.push_back(locate(stop.name, stop.segment, stop.s_ratio, 0.0, "stop"));
  }
  add_unique(indexer_by_name_, config_.indexers, "indexer");
  for (const auto & indexer : config_.indexers) {
    indexers_.push_back(
      locate(indexer.name, indexer.segment, indexer.s_ratio, indexer.zone_m, "indexer"));
  }

  std::map<std::string, std::size_t> models;
  for (std::size_t i = 0; i < config_.shuttles.size(); ++i) {
    const ShuttleConfig & shuttle_config = config_.shuttles[i];
    if (!models.emplace(shuttle_config.model, i).second) {
      throw std::invalid_argument("shuttle model '" + shuttle_config.model + "' is used twice");
    }
    const Located place = locate(
      shuttle_config.model, shuttle_config.segment, shuttle_config.s_ratio, 0.0, "shuttle");
    shuttles_.push_back(Shuttle{shuttle_config.model, place.segment, place.s, false});
  }

  sensor_active_.assign(sensors_.size(), false);
  moves_.assign(shuttles_.size(), 0.0);
  update_sensors();
}

// ---------------------------------------------------------------------------------------------
// Commands and states

void RailSimulation::set_stop_release(std::size_t stop, double value)
{
  Located & located = stops_.at(stop);
  located.has_command = std::isfinite(value);
  located.command = located.has_command ? value : 0.0;
}

void RailSimulation::set_indexer_engage(std::size_t indexer, double value)
{
  Located & located = indexers_.at(indexer);
  located.has_command = std::isfinite(value);
  located.command = located.has_command ? value : 0.0;
}

void RailSimulation::set_switch_request(std::size_t switch_index, double value)
{
  Switch & sw = switches_.at(switch_index);
  sw.has_request = std::isfinite(value);
  sw.request = sw.has_request ? value : 0.0;
}

bool RailSimulation::switch_right(std::size_t switch_index) const
{
  return switches_.at(switch_index).position == Side::kRight;
}

bool RailSimulation::switch_left(std::size_t switch_index) const
{
  return switches_.at(switch_index).position == Side::kLeft;
}

double RailSimulation::stop_release(std::size_t stop) const
{
  const Located & located = stops_.at(stop);
  return located.has_command ? located.command : 0.0;
}

double RailSimulation::indexer_engage(std::size_t indexer) const
{
  const Located & located = indexers_.at(indexer);
  return located.has_command ? located.command : 0.0;
}

const std::string & RailSimulation::shuttle_segment(std::size_t shuttle) const
{
  return segments_.at(static_cast<std::size_t>(shuttles_.at(shuttle).segment)).name;
}

Pose RailSimulation::shuttle_pose(std::size_t shuttle) const
{
  const Shuttle & located = shuttles_.at(shuttle);
  const Polyline & path = segments_.at(static_cast<std::size_t>(located.segment)).path;
  const Point point = path.point_at(located.s);
  return Pose{point.x, point.y, point.z, path.yaw_at(located.s)};
}

std::vector<std::string> RailSimulation::take_events()
{
  std::vector<std::string> events;
  events.swap(events_);
  return events;
}

// ---------------------------------------------------------------------------------------------
// Simulation step

void RailSimulation::step(double dt)
{
  if (!(dt > 0.0)) {
    return;
  }
  update_switches(dt);

  // Free distances are computed on the positions at the start of the step: a shuttle never moves
  // closer than min_gap to the place the shuttle ahead had, which can only have moved forward.
  const double wanted = config_.motion.speed_mps * dt;
  for (std::size_t i = 0; i < shuttles_.size(); ++i) {
    const Shuttle & shuttle = shuttles_[i];
    moves_[i] = (shuttle.derailed || held_by_indexer(shuttle)) ? 0.0 : free_distance(i, wanted);
  }
  for (std::size_t i = 0; i < shuttles_.size(); ++i) {
    if (moves_[i] > 0.0) {
      advance(shuttles_[i], moves_[i]);
    }
  }
  update_sensors();
}

void RailSimulation::update_switches(double dt)
{
  for (Switch & sw : switches_) {
    if (sw.has_request) {
      const Side wanted = is_set(sw.request) ? Side::kRight : Side::kLeft;
      const Side heading = sw.position == Side::kMoving ? sw.target : sw.position;
      if (heading != wanted && !(config_.motion.switch_interlock && occupied(sw))) {
        sw.target = wanted;
        sw.position = Side::kMoving;
        sw.remaining_s = config_.motion.switch_time_s;
        derail_shuttles_on(sw);
      }
    }
    if (sw.position == Side::kMoving) {
      sw.remaining_s -= dt;
      if (sw.remaining_s <= 0.0) {
        sw.position = sw.target;
      }
    }
  }
}

bool RailSimulation::occupies(const Shuttle & shuttle, const Switch & sw) const
{
  for (const int connector : {sw.right_connector, sw.left_connector}) {
    if (shuttle.segment == connector) {
      return true;
    }
    // The body of the shuttle is behind its reference point: it is still on the switch just
    // after the connector.
    const Segment & segment = segments_[static_cast<std::size_t>(connector)];
    if (segment.exit == Exit::kNext && segment.next == shuttle.segment &&
      shuttle.s < config_.motion.body_length_m)
    {
      return true;
    }
  }
  return false;
}

bool RailSimulation::occupied(const Switch & sw) const
{
  for (const Shuttle & shuttle : shuttles_) {
    if (occupies(shuttle, sw)) {
      return true;
    }
  }
  return false;
}

void RailSimulation::derail_shuttles_on(const Switch & sw)
{
  for (Shuttle & shuttle : shuttles_) {
    if (!shuttle.derailed && occupies(shuttle, sw)) {
      shuttle.derailed = true;
      events_.push_back(
        "shuttle " + shuttle.model + " derailed: switch " + sw.name + " turned under it");
    }
  }
}

bool RailSimulation::held_by_indexer(const Shuttle & shuttle) const
{
  for (const Located & indexer : indexers_) {
    if (indexer.has_command && is_set(indexer.command) &&
      distance_along_rail(indexer.segment, indexer.s, shuttle.segment, shuttle.s) <= indexer.size)
    {
      return true;
    }
  }
  return false;
}

int RailSimulation::next_segment(int segment_index) const
{
  const Segment & segment = segments_[static_cast<std::size_t>(segment_index)];
  if (segment.exit == Exit::kNext) {
    return segment.next;
  }
  const Switch & sw = switches_[static_cast<std::size_t>(segment.switch_index)];
  if (sw.position == Side::kMoving) {
    return -1;
  }
  if (segment.exit == Exit::kDiverging) {
    return sw.position == Side::kRight ? sw.right_connector : sw.left_connector;
  }
  if (sw.position != segment.required) {
    return -1;
  }
  return segment.required == Side::kRight ? sw.right_connector : sw.left_connector;
}

double RailSimulation::free_distance(std::size_t shuttle_index, double wanted) const
{
  const Shuttle & me = shuttles_[shuttle_index];
  const double gap = config_.motion.min_gap_m;
  const double lookahead = wanted + gap;
  double limit = wanted;

  int segment_index = me.segment;
  double from = me.s;
  double offset = 0.0;   // distance from the shuttle to `from` on the current segment
  // Each segment is longer than zero, so the walk ends; the bound only guards against a loop of
  // very short segments.
  for (std::size_t visited = 0; visited <= segments_.size(); ++visited) {
    const double to = segments_[static_cast<std::size_t>(segment_index)].path.length();

    for (const Located & stop : stops_) {
      if (stop.segment == segment_index && !(stop.has_command && is_set(stop.command)) &&
        stop.s >= from - kEpsilon && stop.s <= to)
      {
        limit = std::min(limit, offset + std::max(0.0, stop.s - from));
      }
    }
    for (std::size_t j = 0; j < shuttles_.size(); ++j) {
      const Shuttle & other = shuttles_[j];
      if (j == shuttle_index || other.segment != segment_index) {
        continue;
      }
      const bool ahead = offset > 0.0 ? other.s >= from - kEpsilon : other.s > from + kEpsilon;
      if (ahead) {
        limit = std::min(limit, offset + (other.s - from) - gap);
      }
    }

    offset += to - from;
    if (offset >= lookahead) {
      break;
    }
    const int next = next_segment(segment_index);
    if (next < 0) {
      break;   // the shuttle will derail at the end of this segment: advance() reports it
    }
    segment_index = next;
    from = 0.0;
  }
  return std::max(0.0, limit);
}

void RailSimulation::advance(Shuttle & shuttle, double distance)
{
  while (distance > 0.0) {
    const Segment & segment = segments_[static_cast<std::size_t>(shuttle.segment)];
    const double room = segment.path.length() - shuttle.s;
    if (distance < room) {
      shuttle.s += distance;
      return;
    }
    const int next = next_segment(shuttle.segment);
    if (next < 0) {
      shuttle.s = segment.path.length();
      shuttle.derailed = true;
      const Switch & sw = switches_[static_cast<std::size_t>(segment.switch_index)];
      std::string reason = "switch " + sw.name + " was turning";
      if (sw.position != Side::kMoving) {
        reason = std::string("switch ") + sw.name + " is set to the " +
          (sw.position == Side::kRight ? "right" : "left") + " but the shuttle came from the " +
          (segment.required == Side::kRight ? "right" : "left") + " branch";
      }
      events_.push_back("shuttle " + shuttle.model + " derailed at the end of " + segment.name +
        ": " + reason);
      return;
    }
    distance -= room;
    shuttle.segment = next;
    shuttle.s = 0.0;
  }
}

double RailSimulation::distance_along_rail(int seg_a, double s_a, int seg_b, double s_b) const
{
  if (seg_a == seg_b) {
    return std::abs(s_a - s_b);
  }
  // Devices are close to a point compared with the length of a segment: one segment boundary
  // is enough.
  double best = kInfinity;
  const Segment & a = segments_[static_cast<std::size_t>(seg_a)];
  const Segment & b = segments_[static_cast<std::size_t>(seg_b)];
  if (std::find(a.successors.begin(), a.successors.end(), seg_b) != a.successors.end()) {
    best = std::min(best, (a.path.length() - s_a) + s_b);
  }
  if (std::find(b.successors.begin(), b.successors.end(), seg_a) != b.successors.end()) {
    best = std::min(best, (b.path.length() - s_b) + s_a);
  }
  return best;
}

void RailSimulation::update_sensors()
{
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    const Located & sensor = sensors_[i];
    bool active = false;
    for (const Shuttle & shuttle : shuttles_) {
      if (distance_along_rail(sensor.segment, sensor.s, shuttle.segment, shuttle.s) <= sensor.size) {
        active = true;
        break;
      }
    }
    sensor_active_[i] = active;
  }
}

}  // namespace montrac_gz_hardware
