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

// The rail file of montrac_description, loaded as the Gazebo system loads it, and the conveyor
// driven by hand as the shuttle supervision would drive it.

#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "montrac_gz_hardware/rail_config_loader.hpp"
#include "montrac_gz_hardware/rail_simulation.hpp"

using montrac_gz_hardware::RailSimulation;

namespace
{

constexpr double kStep = 0.02;   // controller period of the Gazebo system (50 Hz)

RailSimulation right_rail()
{
  return RailSimulation(montrac_gz_hardware::load_rail_config(MONTRAC_RAIL_FILE));
}

void run(RailSimulation & sim, double seconds)
{
  for (double t = 0.0; t < seconds; t += kStep) {
    sim.step(kStep);
  }
}

bool active(const RailSimulation & sim, const std::string & sensor)
{
  return sim.sensor_active(sim.sensor_index(sensor));
}

}  // namespace

TEST(RightRail, FileMatchesThePlcProgram)
{
  const RailSimulation sim = right_rail();
  EXPECT_EQ(sim.switch_count(), 4u);
  EXPECT_EQ(sim.stop_count(), 10u);
  EXPECT_EQ(sim.indexer_count(), 4u);
  EXPECT_EQ(sim.sensor_count(), 18u);
  EXPECT_EQ(sim.shuttle_count(), 3u);
  for (const char * name : {"A1", "A2", "A11", "A12"}) {
    EXPECT_NO_THROW(sim.switch_index(name));
  }
}

TEST(RightRail, ShuttlesWaitAtTheStops)
{
  RailSimulation sim = right_rail();
  run(sim, 30.0);   // every stop is closed: nothing moves
  for (std::size_t i = 0; i < sim.shuttle_count(); ++i) {
    EXPECT_FALSE(sim.shuttle_derailed(i));
  }
  EXPECT_TRUE(active(sim, "PS20"));
  EXPECT_TRUE(active(sim, "PS23"));
  EXPECT_TRUE(active(sim, "PS4"));
  EXPECT_FALSE(active(sim, "PS21"));
  EXPECT_TRUE(sim.take_events().empty());
}

TEST(RightRail, ShuttleSentToPostP2InFrontOfTheHc10)
{
  RailSimulation sim = right_rail();   // shuttle 1 waits at ST20, before A11

  const std::size_t a11 = sim.switch_index("A11");
  sim.set_switch_request(a11, 1.0);
  run(sim, 2.0);
  ASSERT_TRUE(sim.switch_right(a11));

  sim.set_stop_release(sim.stop_index("ST20"), 1.0);
  run(sim, 20.0);
  EXPECT_TRUE(active(sim, "PS21"));    // waits at ST21, post P2
  EXPECT_TRUE(active(sim, "CPI7"));
  EXPECT_FALSE(active(sim, "PS20"));
  EXPECT_EQ(sim.shuttle_segment(0), "A11_to_A12_outer");
  EXPECT_FALSE(sim.shuttle_derailed(0));

  // Post P2 is next to the HC10 arm: less than a metre from its base in the twin world.
  const montrac_gz_hardware::Pose pose = sim.shuttle_pose(0);
  EXPECT_NEAR(std::hypot(pose.x - (-15.1622), pose.y - (-3.0)), 0.9, 0.2);
}

TEST(RightRail, TheShortSideCannotHoldAShuttleClearOfA12)
{
  // Between A12 and A1 a shuttle waiting at ST1 still has its rear on A12: this is why the team
  // supervision keeps ST1 open. The simulation shows it: turning A12 then derails the shuttle.
  RailSimulation sim = right_rail();
  sim.set_stop_release(sim.stop_index("ST23"), 1.0);   // shuttle 2 goes from T0_HAUT to ST1
  run(sim, 10.0);
  ASSERT_TRUE(active(sim, "PS1"));
  sim.set_switch_request(sim.switch_index("A12"), 1.0);
  sim.step(kStep);
  EXPECT_TRUE(sim.shuttle_derailed(1));
}
