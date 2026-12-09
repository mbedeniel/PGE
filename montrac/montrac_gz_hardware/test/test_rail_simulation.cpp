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

// Behaviour of the conveyor simulation on a small loop with one diverging switch (D) and one
// converging switch (C):
//
//              d_right -- outer -- c_right
//   in --> D <                            > C --> back --> in
//              d_left  -- inner -- c_left

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "montrac_gz_hardware/rail_config_loader.hpp"
#include "montrac_gz_hardware/rail_simulation.hpp"

using montrac_gz_hardware::IndexerConfig;
using montrac_gz_hardware::Point;
using montrac_gz_hardware::Polyline;
using montrac_gz_hardware::RailConfig;
using montrac_gz_hardware::RailSimulation;
using montrac_gz_hardware::SegmentConfig;
using montrac_gz_hardware::SensorConfig;
using montrac_gz_hardware::ShuttleConfig;
using montrac_gz_hardware::StopConfig;
using montrac_gz_hardware::SwitchConfig;

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kStep = 0.01;

SegmentConfig segment(
  const std::string & name, std::vector<Point> points, const std::string & next,
  const std::string & sw = "", const std::string & position = "")
{
  return SegmentConfig{name, points, next, sw, position};
}

// Loop of 9 m; speed 1 m/s, gap 0.4 m, body 0.25 m, switch time 0.5 s.
RailConfig loop()
{
  RailConfig config;
  config.motion.speed_mps = 1.0;
  config.motion.min_gap_m = 0.4;
  config.motion.body_length_m = 0.25;
  config.motion.switch_time_s = 0.5;
  config.segments = {
    segment("in", {{0, 0, 0}, {1, 0, 0}}, "", "D"),
    segment("d_right", {{1, 0, 0}, {1.2, 0.2, 0}}, "outer"),
    segment("d_left", {{1, 0, 0}, {1.2, 0, 0}}, "inner"),
    segment("outer", {{1.2, 0.2, 0}, {2.8, 0.2, 0}}, "", "C", "right"),
    segment("inner", {{1.2, 0, 0}, {2.8, 0, 0}}, "", "C", "left"),
    segment("c_right", {{2.8, 0.2, 0}, {3, 0, 0}}, "back"),
    segment("c_left", {{2.8, 0, 0}, {3, 0, 0}}, "back"),
    segment("back", {{3, 0, 0}, {3, -1, 0}, {0, -1, 0}, {0, 0, 0}}, "in"),
  };
  config.switches = {
    SwitchConfig{"D", false, "d_right", "d_left", "left"},
    SwitchConfig{"C", true, "c_right", "c_left", "left"},
  };
  config.stops = {StopConfig{"ST_in", "in", 0.9}, StopConfig{"ST_outer", "outer", 0.5}};
  config.sensors = {
    SensorConfig{"PS_in", "in", 0.9, 0.05},
    SensorConfig{"PS_outer", "outer", 0.5, 0.05},
    SensorConfig{"CP_right", "d_right", 0.9, 0.05},
  };
  config.indexers = {IndexerConfig{"PI_outer", "outer", 0.5, 0.05}};
  config.shuttles = {ShuttleConfig{"shuttle_1", "in", 0.1}};
  return config;
}

void run(RailSimulation & sim, double seconds)
{
  for (double t = 0.0; t < seconds; t += kStep) {
    sim.step(kStep);
  }
}

}  // namespace

TEST(Polyline, PointAndHeading)
{
  const Polyline path({{0, 0, 0}, {1, 0, 0}, {1, 1, 0}});
  EXPECT_NEAR(path.length(), 2.0, 1e-12);
  const Point middle = path.point_at(1.5);
  EXPECT_NEAR(middle.x, 1.0, 1e-12);
  EXPECT_NEAR(middle.y, 0.5, 1e-12);
  EXPECT_NEAR(path.yaw_at(0.0), 0.0, 1e-12);
  EXPECT_NEAR(path.yaw_at(1.0), M_PI / 4.0, 1e-12);   // mean of the two edges at the corner
  EXPECT_NEAR(path.yaw_at(2.0), M_PI / 2.0, 1e-12);
  EXPECT_NEAR(path.point_at(5.0).y, 1.0, 1e-12);      // clamped
}

TEST(RailSimulation, StopsAreClosedByDefaultAndHoldTheShuttle)
{
  RailSimulation sim(loop());
  run(sim, 2.0);
  EXPECT_EQ(sim.shuttle_segment(0), "in");
  EXPECT_NEAR(sim.shuttle_distance(0), 0.9, 1e-9);
  EXPECT_TRUE(sim.sensor_active(sim.sensor_index("PS_in")));
  EXPECT_EQ(sim.stop_release(sim.stop_index("ST_in")), 0.0);

  sim.set_stop_release(sim.stop_index("ST_in"), 1.0);
  run(sim, 0.5);
  EXPECT_EQ(sim.shuttle_segment(0), "inner");    // switch D is on the left at start
  EXPECT_FALSE(sim.sensor_active(sim.sensor_index("PS_in")));
  EXPECT_EQ(sim.stop_release(sim.stop_index("ST_in")), 1.0);
}

TEST(RailSimulation, ShuttleKeepsTheGapBehindAnother)
{
  RailConfig config = loop();
  config.shuttles = {ShuttleConfig{"leader", "in", 0.5}, ShuttleConfig{"follower", "back", 0.5}};
  RailSimulation sim(config);
  run(sim, 10.0);
  EXPECT_NEAR(sim.shuttle_distance(0), 0.9, 1e-9);
  EXPECT_EQ(sim.shuttle_segment(1), "in");
  EXPECT_NEAR(sim.shuttle_distance(1), 0.5, 0.011);   // 0.9 - gap
  EXPECT_FALSE(sim.shuttle_derailed(0));
  EXPECT_FALSE(sim.shuttle_derailed(1));
}

TEST(RailSimulation, SwitchTurnsAndRoutesTheShuttle)
{
  RailSimulation sim(loop());
  const std::size_t d = sim.switch_index("D");
  EXPECT_TRUE(sim.switch_left(d));
  sim.set_switch_request(d, 1.0);
  sim.step(kStep);
  EXPECT_FALSE(sim.switch_left(d));    // turning: no position confirmed
  EXPECT_FALSE(sim.switch_right(d));
  run(sim, 0.6);
  EXPECT_TRUE(sim.switch_right(d));

  sim.set_stop_release(sim.stop_index("ST_in"), 1.0);
  run(sim, 1.5);
  EXPECT_EQ(sim.shuttle_segment(0), "outer");
  EXPECT_NEAR(sim.shuttle_distance(0), 0.8, 1e-9);   // waits at ST_outer
  EXPECT_TRUE(sim.sensor_active(sim.sensor_index("PS_outer")));
  EXPECT_FALSE(sim.shuttle_derailed(0));
}

TEST(RailSimulation, NanRequestLeavesTheSwitch)
{
  RailSimulation sim(loop());
  const std::size_t d = sim.switch_index("D");
  sim.set_switch_request(d, kNaN);
  run(sim, 1.0);
  EXPECT_TRUE(sim.switch_left(d));
}

TEST(RailSimulation, SwitchTurningUnderAShuttleDerailsIt)
{
  RailConfig config = loop();
  config.shuttles = {ShuttleConfig{"shuttle_1", "d_left", 0.5}};
  RailSimulation sim(config);
  sim.set_switch_request(sim.switch_index("D"), 1.0);
  sim.step(kStep);
  EXPECT_TRUE(sim.shuttle_derailed(0));
  const std::vector<std::string> events = sim.take_events();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_TRUE(events[0].find("turned under it") != std::string::npos);
  EXPECT_TRUE(sim.take_events().empty());
}

TEST(RailSimulation, InterlockWaitsUntilTheSwitchIsClear)
{
  RailConfig config = loop();
  config.motion.switch_interlock = true;
  config.stops.clear();
  config.shuttles = {ShuttleConfig{"shuttle_1", "d_left", 0.5}};
  RailSimulation sim(config);
  const std::size_t d = sim.switch_index("D");
  sim.set_switch_request(d, 1.0);
  sim.step(kStep);
  EXPECT_TRUE(sim.switch_left(d));    // shuttle on the switch: the rotation waits
  EXPECT_FALSE(sim.shuttle_derailed(0));
  run(sim, 0.5);                      // the shuttle has left the switch (connector and body)
  EXPECT_FALSE(sim.switch_left(d));
  run(sim, 0.6);
  EXPECT_TRUE(sim.switch_right(d));
  EXPECT_FALSE(sim.shuttle_derailed(0));
}

TEST(RailSimulation, BodyStillOnTheSwitchJustAfterTheConnector)
{
  RailConfig config = loop();
  config.shuttles = {ShuttleConfig{"shuttle_1", "inner", 0.1}};   // 0.16 m after d_left
  RailSimulation sim(config);
  sim.set_switch_request(sim.switch_index("D"), 1.0);
  sim.step(kStep);
  EXPECT_TRUE(sim.shuttle_derailed(0));
}

TEST(RailSimulation, ConvergingSwitchOnTheOtherBranchDerails)
{
  RailConfig config = loop();
  config.stops.clear();
  config.shuttles = {ShuttleConfig{"shuttle_1", "outer", 0.9}};   // C is on the left
  RailSimulation sim(config);
  run(sim, 1.0);
  EXPECT_TRUE(sim.shuttle_derailed(0));
  EXPECT_EQ(sim.shuttle_segment(0), "outer");
  const std::vector<std::string> events = sim.take_events();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_TRUE(events[0].find("came from the right branch") != std::string::npos);
}

TEST(RailSimulation, EngagedIndexerHoldsTheShuttle)
{
  RailConfig config = loop();
  config.shuttles = {ShuttleConfig{"shuttle_1", "outer", 0.5}};
  RailSimulation sim(config);
  sim.set_stop_release(sim.stop_index("ST_outer"), 1.0);
  sim.set_indexer_engage(sim.indexer_index("PI_outer"), 1.0);
  run(sim, 1.0);
  EXPECT_NEAR(sim.shuttle_distance(0), 0.8, 1e-9);
  EXPECT_EQ(sim.indexer_engage(sim.indexer_index("PI_outer")), 1.0);

  sim.set_indexer_engage(sim.indexer_index("PI_outer"), 0.0);
  run(sim, 0.2);
  EXPECT_GT(sim.shuttle_distance(0), 0.9);
}

TEST(RailSimulation, SensorAcrossASegmentBoundary)
{
  RailConfig config = loop();
  config.switches[0].initial_position = "right";
  config.shuttles = {ShuttleConfig{"shuttle_1", "outer", 0.0}};
  RailSimulation sim(config);
  // CP_right is 0.028 m before the end of d_right; the shuttle is at the start of outer.
  EXPECT_TRUE(sim.sensor_active(sim.sensor_index("CP_right")));
}

TEST(RailSimulation, ConfigurationErrors)
{
  RailConfig config = loop();
  config.stops.push_back(StopConfig{"ST_bad", "nowhere", 0.5});
  EXPECT_THROW(RailSimulation{config}, std::invalid_argument);

  config = loop();
  config.sensors.push_back(SensorConfig{"PS_bad", "in", 1.5, 0.05});
  EXPECT_THROW(RailSimulation{config}, std::invalid_argument);

  config = loop();
  config.segments[3].required_position = "";   // converging switch without branch
  EXPECT_THROW(RailSimulation{config}, std::invalid_argument);

  config = loop();
  config.stops.push_back(StopConfig{"ST_in", "in", 0.1});   // twice
  EXPECT_THROW(RailSimulation{config}, std::invalid_argument);

  config = loop();
  config.segments[0].switch_name = "";   // no exit
  EXPECT_THROW(RailSimulation{config}, std::invalid_argument);
}

TEST(SegmentPoints, ReadsColumnsByName)
{
  std::istringstream csv("index,x,y,z\n0,1.5,2,3\n\n1, 4 ,5,6\r\n");
  const std::vector<Point> points = montrac_gz_hardware::read_segment_points(csv, "test");
  ASSERT_EQ(points.size(), 2u);
  EXPECT_NEAR(points[1].x, 4.0, 1e-12);
  EXPECT_NEAR(points[1].z, 6.0, 1e-12);

  std::istringstream bad("index,x,y,z\n0,1,a,3\n");
  EXPECT_THROW(montrac_gz_hardware::read_segment_points(bad, "test"), std::invalid_argument);
  std::istringstream no_z("x,y\n1,2\n");
  EXPECT_THROW(montrac_gz_hardware::read_segment_points(no_z, "test"), std::invalid_argument);
}
