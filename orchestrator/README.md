# Orchestrator of the J1 cycle

The orchestrator (work package L1) runs the reference scenario J1 on the right side of the cell: the right HC10
puts a cube on a shuttle of the right Montrac, the shuttle makes a full loop and comes back, the HC10 takes the cube
back. It implements the state machine of the specification "Machine à états — Orchestrateur pick & place
Yaskawa / Montrac" (version 3, 9/12/2026) with the same states, function names and prototypes.

```text
 HMI (or ros2 service call)
     │  /orchestrator/start, /orchestrator/stop, /orchestrator/reset        /orchestrator/state
 orchestrator (pge_orchestrator): state machine thread + safety_monitor() thread
     │                                              │
     │  action  /yaskawa_RIGHT/pick_place           │  service /conveyor/envoyer_navette
     │  service /yaskawa_RIGHT/pick_place/check_ready  topics  /conveyor/navettes, ps22, ps21, cmd/liberer_navette
     │                                              │  services /conveyor/set_supervision, st*/set_release (ERROR)
 pick_place_server (mfja_yaskawa_pick_place)       conveyor_node (montrac_conveyor)
     MoveIt, arm_controller, gripper_controller        team supervision, gpio_controller: PLC or Gazebo
```

| Package | Content |
|---|---|
| `pge_orchestrator` | `machine.py` (state machine and safety monitor, no ROS), `orchestrator_node.py` (the functions over ROS 2, HMI services and state topic), `fake_cell.py` (fake Yaskawa and Montrac), configuration, launch, tests |
| `pge_orchestrator_interfaces` | `StartCycle.srv` and `CycleState.msg`, for the HMI |
| `pge_gazebo` | The whole cycle in Gazebo, in the twin's Room 315: one launch (`room315_cycle.launch.py`), the cube carried by the gripper and the shuttles (`cube_node`) |
| `pge_bringup` | The whole cycle on the real cell: one launch (`real_cell.launch.py`), also as a rehearsal without hardware |

## State machine

Every state calls one function; the boolean it returns chooses the transition.

| State | Function | true → | false → |
|---|---|---|---|
| IDLE | `wait_start()` | VERIFYING | IDLE (START refused, reason sent back) |
| VERIFYING | `verify()` | CALLING_SHUTTLE | ERROR |
| CALLING_SHUTTLE | `call_shuttle(shuttle, station)` | LOADING | ERROR |
| LOADING | `pick_place(source, station)` | CIRCULATING | ERROR |
| CIRCULATING | `circulate_shuttle(shuttle, [station])` | UNLOADING | ERROR |
| UNLOADING | `pick_place(station, destination)` | DONE | ERROR |
| DONE | `report_done()` | IDLE | — |
| ERROR | `handle_error(code)` | IDLE | ERROR (called again) |

| Function | What it does over ROS 2 |
|---|---|
| `wait_start() -> bool` | Waits for `/orchestrator/start`; checks the parameters against the configuration |
| `verify() -> bool` | `pick_place/check_ready` of the arm; `envoyer_navette` available, conveyor states fresh (post sensors, `navettes`), as many tracked shuttles as `expected_shuttles` (a shuttle counted twice blocks the routes), the chosen one detected |
| `call_shuttle(shuttle: int, station: str) -> bool` | `envoyer_navette(NAV_<shuttle>, station)`; with `shuttle` 0 the supervision picks the closest free shuttle and the orchestrator keeps its number for the rest of the cycle |
| `pick_place(pick_station: str, place_station: str) -> bool` | Goal of the action `pick_place`; true when the result is a success |
| `circulate_shuttle(shuttle: int, stations: list[str]) -> bool` | For each station: if the shuttle is already there, `cmd/liberer_navette` and wait until it has left (`shuttle_leave_timeout_s`): presence sensor of the post off and `navettes` placing it in the next section; then `envoyer_navette` to the station. `[station]` makes the full loop |
| `report_done() -> bool` | End of the cycle on the state topic |
| `handle_error(code: str) -> bool` | Safe stop (below), cause on the state topic, then true once the operator pressed RESET |

`safety_monitor()` runs in the background from the start of a cycle to DONE or ERROR. It watches three events;
the first one sets the error code, asks the running function to return at once, and the machine goes to ERROR:

| Code | Event | Cause | State |
|---|---|---|---|
| `NOT_READY` | FAIL | `verify()` returned false | VERIFYING |
| `SHUTTLE_CALL_FAILED` | FAIL | `call_shuttle()` returned false | CALLING_SHUTTLE |
| `LOADING_FAILED` | FAIL | `pick_place(source, station)` returned false | LOADING |
| `TRANSPORT_FAILED` | FAIL | `circulate_shuttle()` returned false | CIRCULATING |
| `UNLOADING_FAILED` | FAIL | `pick_place(station, destination)` returned false | UNLOADING |
| `TIMEOUT_<STATE>` | TIMEOUT | the state lasted longer than its limit (`timeout_s` in the configuration) | any active state |
| `ABORTED` | ABORT | `/orchestrator/stop` (Stop on the HMI) | any active state |

`handle_error(code)`, in this order: the arm (a goal still running is cancelled: the motion stops at once and
`arm_controller` holds the arm); the conveyor (`set_supervision false`, then every stop `st*/set_release false`:
each shuttle halts at its next stop); the cause on the state topic; then it waits for RESET, turns the supervision
back on and returns true. If the conveyor does not answer, the safe stop is retried every second and RESET is
refused until it succeeds. This software stop does not replace the emergency stops and the cell's protections.

## Interfaces for the HMI

In `/orchestrator` (namespace of the launch file):

| Name | Type | Role |
|---|---|---|
| `start` | service `pge_orchestrator_interfaces/srv/StartCycle` | START: `shuttle` (0 = closest free, n = `NAV_n`), `source` (`YR<n>`), `station` (`MR<n>`), `destination` (`YR<n>`); answer `success`, `message` (reason of a refusal) |
| `stop` | service `std_srvs/srv/Trigger` | Stop during a cycle (ABORT) |
| `reset` | service `std_srvs/srv/Trigger` | RESET in ERROR, accepted once the cell is stopped |
| `state` | topic `pge_orchestrator_interfaces/msg/CycleState` | `state`, `function` (with its arguments), the cycle parameters, `error_code`, `error_state`, `message` for the operator; at each change and every second; reliable, transient local, depth 10: subscribe with the same QoS so that no state is missed (DONE is followed by IDLE within a millisecond), and a new HMI gets the last states at once |

States, in a terminal of their own:

```bash
ros2 topic echo /orchestrator/state pge_orchestrator_interfaces/msg/CycleState
```

START:

```bash
ros2 service call /orchestrator/start pge_orchestrator_interfaces/srv/StartCycle "{shuttle: 0, source: YR1, station: MR1, destination: YR3}"
```

Stop, only to interrupt a cycle:

```bash
ros2 service call /orchestrator/stop std_srvs/srv/Trigger
```

RESET, once the state is ERROR:

```bash
ros2 service call /orchestrator/reset std_srvs/srv/Trigger
```

Give the type to `ros2 topic echo`, as above: without it, the command asks the ROS 2 daemon, and a daemon started
before the nodes (or in another environment) answers "Could not determine the type". `ros2 daemon stop` also clears
it.

Names of the places: `YR<n>` = table spot n of the Yaskawa Right (`config/montrac_cycle.yaml` of
`mfja_yaskawa_pick_place`), `MR<n>` = station n of the Montrac Right, at post P<n> of the conveyor (`STATIONS` in
`montrac_conveyor/devices.py`). `config/orchestrator.yaml` lists those an operator may choose: YR1 to YR3, MR1, MR2.

## Running

Build (workspace of the root README, sourced):

```bash
colcon build --symlink-install --packages-up-to pge_orchestrator mfja_yaskawa_pick_place mfja_yaskawa_bringup montrac
```

**Without hardware, for the HMI:** the fake cell offers the interfaces of the arm and of the conveyor (same names,
same types); a pick and place takes about 2 s and a shuttle trip 1 s. A released shuttle leaves its post after
`leave_s` (0.5 s) and the tracking places it in the next section `next_sensor_s` (0.5 s) later, as the supervision
does at the next sensor. No callback of the fake cell waits: a pick and place and a shuttle trip await a future that
its timers complete, so it runs on a single-threaded executor.

The orchestrator node runs on a single-threaded executor too (since 0.3.1): its callbacks are short, the state
machine and the safety monitor have threads of their own. With a `MultiThreadedExecutor` (one thread per CPU) the
whole process stalled for seconds at a time: arm feedback up to 7 s late, shuttle trips seconds longer, and the safety
monitor seeing the cell that late (measured with the fake cell, 10/12/2026: 4 to 12 stalls of more than 2 s in two
minutes; single-threaded: none, callbacks within 10 ms, 44 cycles of 2.7 s).

```bash
ros2 launch pge_orchestrator orchestrator.launch.py fake_cell:=true
```

Errors can be provoked at any time: `ros2 param set /fake_cell arm_ready false` (NOT_READY), `fail_pick_place true`
(LOADING_FAILED or UNLOADING_FAILED), `fail_shuttle true` (SHUTTLE_CALL_FAILED or TRANSPORT_FAILED),
`stage_s 100.0` (TIMEOUT_LOADING once `timeout_s.loading` has passed). Started with
`ros2 run pge_orchestrator fake_cell --ros-args -p shuttles:=2`, the fake conveyor tracks two shuttles: NOT_READY,
as with a shuttle counted twice.

**Arm with mock hardware, Montrac in Gazebo**, one terminal each:

```bash
ros2 launch montrac_gazebo montrac_gazebo.launch.py shuttles:=1 gui:=false
```
```bash
ros2 launch mfja_yaskawa_bringup yaskawa_mock.launch.py robot_model:=hc10 publish_robot_tf:=false
```
```bash
ros2 service call /yaskawa_RIGHT/start_point_queue_mode motoros2_interfaces/srv/StartPointQueueMode {}
ros2 control switch_controllers -c /yaskawa_RIGHT/controller_manager --activate arm_controller
ros2 launch mfja_yaskawa_bringup yaskawa_moveit.launch.py robot:=right
```
```bash
ros2 run mfja_yaskawa_pick_place pick_place_server
```
```bash
ros2 launch pge_orchestrator orchestrator.launch.py
```

Then START as above, and watch the state topic, RViz (the arm and the cube of the planning scene) and
`ros2 topic echo /conveyor/navettes std_msgs/msg/String` (the shuttle). At speed scaling 0.05 one pick and place
takes a few minutes; in Gazebo the shuttle takes up to about 40 s to reach MR1 and 35 s for the loop back to it.
`gui:=false` runs Gazebo without its window: with MoveIt and RViz as well, the window loads the computer, and the
first run (10/12/2026) paused for 1 to 3 s now and then. Leave it out to watch the shuttle in Gazebo.

Before START, `ros2 topic echo --once /conveyor/navettes std_msgs/msg/String` should show one shuttle
(`count: 1`). If it shows more, call `ros2 service call /conveyor/reset_tracking std_srvs/srv/Trigger`: the shuttle
is found again at its next sensor. The orchestrator checks it too (`expected_shuttles`) and refuses to start
otherwise.

**Everything in Gazebo, in the twin's Room 315** (right Montrac, right HC10 in the physics engine, MoveIt, the
pick and place server, the orchestrator, a cube): one launch. Needs the twin (`mfja_3rd_floor_gz`), MoveIt and
`motoman_hc10_moveit_config`, as in the root README; build with
`colcon build --symlink-install --packages-up-to pge_gazebo`.

```bash
ros2 launch pge_gazebo room315_cycle.launch.py
```

Wait for `Room 315 up: arm, Montrac and cube (YR1) in the world` (about a minute); the Gazebo window then opens on
the right cell, with RViz. START in another terminal, as above. `gui:=false` and `rviz:=false` run without the
windows; `shuttles:=2` puts two shuttles on the rail (then set `expected_shuttles`).

What the launch does, in order: the twin's room (`room_315_only`, without its own robots, its shuttle node off, no
window), then the Montrac and the HC10 spawned into it (the commands of their READMEs with `start_gazebo:=false`),
MoveIt on simulated time with the planning model of the arm in the twin, the pick and place server with the places
of the twin, the cube, the orchestrator, `start_arm.py` of `mfja_yaskawa_bringup` (`start_point_queue_mode`, then
`arm_controller` active), and the Gazebo window last, so that it draws every model.

- **Places of the twin.** In the twin, the right rail is not where the real cell has it relative to the arm: the
  shuttle at P1 is 0.31 m lower and about 0.3 m further away than the taught MR1, and P2 is on the other side of P1.
  With the taught joints the gripper would stop above the edge of the table. The launch therefore uses
  `mfja_yaskawa_pick_place/config/montrac_cycle_twin.yaml`: the taught table spots, home and handover, and MR1, MR2
  computed onto the twin's shuttles (taught: false, so the server warns), at speed scaling 0.10. The real cell keeps
  `montrac_cycle.yaml`.
- **Planning model of the twin.** MoveIt plans with the same arm and gripper, base_link at the same place, but with
  the twin's table, rail and cell frame around it (`mfja_yaskawa_bringup/config/moveit_twin/`): the real model would
  avoid a rail that is not there in Gazebo and hit the one that is.
- **Simulated time.** The arm's controllers run on Gazebo's clock: MoveIt, its TF and the pick and place server use
  it too (`use_sim_time`); a slow computer then only makes the cycle longer. The orchestrator keeps the wall clock: its
  timeouts are wall-clock times.
- **The cube.** The fingers are not simulated, so the cube is not grasped by contact: `cube_node` moves a kinematic
  cube in Gazebo (no collision). It starts on YR1 (`cube_start`); a close request of the gripper with the TCP on the
  cube takes it, an open request puts it down, on the shuttle's top plate when there is one under it; a cube on a
  shuttle rides with it. The node logs each step (`cube taken`, `cube put on room315_right_shuttle_1`).

Run in the cloud (headless, 10/12/2026, real-time factor 0.5): YR1 → MR1 → loop → YR3, DONE 204 s after START (CALLING_SHUTTLE
31 s, LOADING 77 s, CIRCULATING 34 s, UNLOADING 62 s), TCP errors under 0.4 mm, the cube taken at YR1, carried
by the shuttle round the loop, taken at MR1 and put on YR3; then YR3 → MR1 → YR1, DONE after 236 s; then Stop in
LOADING: ABORTED, the arm held, RESET. Run on Niel's laptop (10/12/2026, with both windows): YR1 → MR1 → loop → YR3,
DONE 176 s after START (CALLING_SHUTTLE 15 s, LOADING 74 s, CIRCULATING 32 s, UNLOADING 56 s), the cube taken at YR1,
put on the shuttle, taken back at MR1 and put on YR3.

### The real cell, in one launch

`pge_bringup` starts the whole cycle on the real cell (right HC10, right Montrac, MoveIt, the pick and place server,
the orchestrator) with one command, as `pge_gazebo` does in Gazebo. On the PC that drives the robots, build it in the
`(pge)` shell of the root README ("Workspace on the PC that drives the robots"):

```bash
colcon build --symlink-install --packages-up-to pge_bringup --cmake-args -DBUILD_TESTING=OFF
```

Then three terminals:

1. the micro-ROS agent, started as usual on that PC;
2. the cell, in a normal terminal (not `pge_shell.sh`): MoveIt comes from the PC's own workspace, and ours is added
   on top of it, as for the pick and place program:
   ```bash
   source ~/pge_ws/install/local_setup.bash
   ros2 launch pge_bringup real_cell.launch.py plc_host:=<PLC address> faulty_sensors:=PS22,CPI8
   ```
   `faulty_sensors:=PS22,CPI8` as long as the sensors of post P1 do not work (below); start the cycle with MR2.
3. START and the state topic, as above.

The only value to give is the address of the Montrac PLC (platform wiki; it is never stored in the repository).
Nothing is given for the micro-ROS agent: MotoROS2, on the robot controller, connects to the agent at the address set
in its own configuration, and the PC only runs the agent. While MotoROS2 is not seen, the launch says so every 15 s
and what to check.

In order, the launch starts:

1. the right Montrac (`montrac_bringup`, `hardware:=real`): its PLC, and the team supervision driving the shuttles;
2. `wait_motoros2.py` (`mfja_yaskawa_bringup`): waits until the joint states of MotoROS2 arrive, then prints the
   joints and `robot_status`. The hardware interface of the arm reads zeros until then, so the arm comes after it;
3. the right HC10 on ros2_control (`yaskawa_real.launch.py`, `arm_controller` inactive), MoveIt with the planning
   model of the real cell, the pick and place server with the taught places (`montrac_cycle.yaml`, speed scaling
   0.05), the orchestrator;
4. `start_arm.py --stay` (`mfja_yaskawa_bringup`): steps 2 to 4 of the procedure of the Yaskawa README. It checks
   that ros2_control reads the arm where MotoROS2 says it is (within 0.01 rad), calls `start_point_queue_mode` once
   (servos on), then activates `arm_controller`: the arm holds its position. Any answer other than READY is printed
   with its reason (key not on REMOTE, alarm, emergency stop) and the servos stay off: nothing is retried, so they
   never come on later by themselves. The rest of the cell keeps running: remove the cause, then start the arm
   again (below) or Ctrl+C and launch again. `start_arm:=false` leaves this step to the operator.

START once `arm_controller active: the arm holds its position and can move` is printed. **Ctrl+C** in terminal 2
stops everything: the orchestrator cancels a pick and place in progress, the Montrac hardware closes every stop, and
`start_arm.py` ends point-queue mode (`stop_traj_mode`, step 6 of the procedure) once ros2_control no longer sends
points. The agent keeps running in terminal 1.

**If the arm did not start** (key not on REMOTE at launch, alarm, emergency stop), START is refused in VERIFYING with
NOT_READY and the reason of the arm, also on the HMI. RESET does not start the arm again: a second START fails the same
way. Remove the cause, then start the arm in a third terminal, without relaunching the cell:

```bash
source ~/pge_ws/install/local_setup.bash
ros2 run mfja_yaskawa_bringup start_arm.py --robot right --stay
```

Wait for `arm_controller active: the arm holds its position and can move`, then RESET (if the orchestrator is in
ERROR) and START. Keep that terminal open; at the end, Ctrl+C the launch first, then that terminal, which ends
point-queue mode.

| Argument | Default | |
|---|---|---|
| `plc_host` | none | Address of the Montrac PLC; needed unless `rehearsal:=true` |
| `plc_port` | `502` | Modbus TCP port of the PLC |
| `faulty_sensors` | none | Montrac sensors known not to work, for instance `PS22,CPI8` ([`montrac/`](../montrac/README.md)) |
| `start_arm` | `true` | `false`: `arm_controller` stays inactive, point-queue mode and activation by hand |
| `rviz` | `true` | RViz window of MoveIt |
| `places_file` | `montrac_cycle.yaml` | Places of the arm (the taught ones by default) |
| `rehearsal` | `false` | `true`: no hardware (below) |
| `gui` | `false` | Gazebo window of the rehearsal |

Before START on the real cell: the platform manager has agreed, the teach pendant is in hand with its emergency stop,
the key is on REMOTE, the robot group is selected on the pendant (gripper), nobody is in the arm's reach, one shuttle is
on the right Montrac and the cube is on the source spot. Keep the speed scaling at 0.05. The HC10 reached the shuttle
at P2 from the taught MR2 on 10/12/2026; P1 (MR1) is to check once its sensors work. On 10/12/2026 the two sensors of
post P1 (MR1) did not see the shuttle: without `faulty_sensors:=PS22,CPI8` the supervision counts a shuttle leaving P2 twice
and the cycle stops in CIRCULATING (see [`montrac/`](../montrac/README.md)); with it, the cycle runs with MR2, and MR1
waits for the repair. A terminal with another
`ROS_DOMAIN_ID` (left from a rehearsal) does not see MotoROS2: the launch warns about it.

**Rehearsal** on a computer that is not connected to the robots (or with another `ROS_DOMAIN_ID`, since the mock arm has
the names of the real one): the same launch and the same start-up, with the arm on mock hardware and its MotoROS2
imitation, and the Montrac in Gazebo with one shuttle. Needs `montrac_gazebo`, MoveIt and `motoman_hc10_moveit_config`,
as for the run with the mock arm above.

```bash
ros2 launch pge_bringup real_cell.launch.py rehearsal:=true
```

Checked in the cloud (10/12/2026, without windows):

- rehearsal: `Cell ready` 8 s after the launch; YR1 → MR1 → loop → YR3, DONE 244 s after START (CALLING_SHUTTLE 18 s,
  LOADING 108 s, CIRCULATING 37 s, UNLOADING 80 s);
- real path, with stand-ins for the hardware (a Modbus server in place of the PLC, a node offering the point-queue
  services and topics of MotoROS2) and the real hardware interface `motoros2_hw_interfaces`: the Montrac connected
  at once, the launch waited for MotoROS2 with a reminder every 15 s, then started the arm; a refused
  `start_point_queue_mode` (105, key not on REMOTE) left the servos off with that reason; accepted, the arm was read
  where MotoROS2 put it (gap 0), held, and ran one pick and place YR1 → MR1 through the hardware interface; Ctrl+C
  during a motion stopped the launch in 3 s, closed the 10 stops of the Montrac, and `stop_traj_mode` was accepted 1 s
  later. Without the arm started, Ctrl+C stopped everything in 3 s.

Ctrl+C on the orchestrator (or on its launch) cancels a running pick and place before the node stops; a shuttle on
its way goes on to its target.

## Choices, and why

- **A plain rclpy node, the logic apart.** The states, transitions and the safety monitor are in `machine.py`,
  which does not use ROS: they are tested with fake functions in a fraction of a second. The node only implements
  the seven functions and the HMI services.
- **The blocks keep their own interfaces.** The arm offers an action (a pick and place lasts minutes, reports its
  stages and can be cancelled); the Montrac keeps the team supervision's `envoyer_navette` service unchanged, so
  the team's tools and the orchestrator call the same thing.
- **Shuttle 0 = the closest free one.** The supervision numbers the shuttles `NAV_1`, `NAV_2`, `NAV_3` in the
  order it detects them, not by physical shuttle: the operator usually lets it choose, and the orchestrator keeps
  the number it got for the loop and the unloading.
- **The loop = release, then call back.** The supervision counts a shuttle already at its target as arrived, so
  sending it to its own station does nothing. The shuttle is released (it leaves the post for the central loop),
  then sent back to the station: from P1 it passes T6_OUEST, the central loop and P2, and stops at P1 again.
- **Stop now, stops closed.** On an error the arm stops at once (its goal is cancelled); the supervision is set to
  tracking only, because while it drives it rewrites the stops every 80 ms, then every stop is closed. A trip
  asked with `envoyer_navette` cannot be cancelled: the shuttle halts at its next stop and the service call ends
  on its own timeout. RESET turns the supervision back on: the shuttles move again as the supervision decides.
- **Functions return as soon as they are asked.** Each function waits in short steps and returns false when
  `safety_monitor()` raises an event, so TIMEOUT and ABORT take effect within a fraction of a second; the event that came first
  gives the error code.
- **No camera.** `true` means that the block executed the action without reporting an error: nothing checks that
  the cube was grasped or stayed on the shuttle.
- **The Montrac is checked on its sensors, not only on its tracking.** The supervision's tracking can be wrong (a
  shuttle counted twice): `verify()` compares the number of tracked shuttles with `expected_shuttles`, and
  `circulate_shuttle()` calls a released shuttle back only when the post sensor is off and the supervision has seen
  it in the next section: called back while still tracked at the post (about 3 s at 0.2 m/s, until the next
  sensor), the supervision takes it as arrived at once and counts it as a new shuttle at its next sensor. A failed
  trip reports what the supervision says about the shuttle (section and decision, from `navettes`), which tells why
  it waits.

## Tests

`colcon test --packages-select pge_orchestrator mfja_yaskawa_pick_place pge_gazebo pge_bringup`:

- `pge_orchestrator/test/test_machine.py`: the machine with fake functions (calls and their order, the code of each
  failure, timeout and Stop interrupting a function, refused START, ERROR held until `handle_error` succeeds, two
  cycles in a row, checks of the START parameters);
- `pge_orchestrator/test/test_with_fake_cell.py`: the orchestrator node against the fake cell through the HMI
  services and the state topic (full cycle, refused START, Stop during LOADING then RESET with the stops closed and
  the supervision restored, arm not ready, shuttle failure, unloading failure, timeout of LOADING, two shuttles
  tracked for one expected, a released shuttle that stays on its post, a released shuttle called back only once the
  tracking has seen it leave);
- `mfja_yaskawa_pick_place/test/test_server.py`: the action server with a stand-in for the motions (goals,
  feedback, cancel within a stage, refusals, `check_ready`);
- `pge_gazebo/test/test_cube_logic.py`: the cube of the Gazebo test (taken only with the TCP on it, follows the TCP,
  put on the shuttle's top plate, rides round the loop, taken back from the shuttle, put down elsewhere).
- `pge_bringup/test/test_real_cell_launch.py`: the launch of the real cell refuses to start without the address of
  the PLC, starts the Montrac then waits for MotoROS2 and passes `faulty_sensors` to it, and the rehearsal starts the
  mock arm with the Montrac in Gazebo.

Runs with the mock arm and the Montrac in Gazebo (`shuttles:=1`):

- 10/12/2026, first run: VERIFYING, CALLING_SHUTTLE (1 s) and LOADING (108 s, every motion checked) passed;
  CIRCULATING failed with TRANSPORT_FAILED after 90 s, because the supervision tracked one shuttle twice (see "No
  sensor change is lost" in [`montrac/`](../montrac/README.md), fixed in `montrac_conveyor` 0.2.0);
- 10/12/2026, with `montrac_conveyor` 0.2.0: one shuttle tracked, MR1 reached in 1.7 s, which is ten times too fast:
  the Gazebo system moved the shuttles at 2.1 m/s (fixed in `montrac_gz_hardware` 0.2.0, see
  [`montrac/`](../montrac/README.md)). Stopped in LOADING by a Stop sent right after START: ABORTED, safe stop and
  RESET as expected;
- offline (rail simulation), the next step would have failed: `circulate_shuttle` called the shuttle back as
  soon as the post sensor went off, while the supervision still placed it at the post (3 s at 0.2 m/s); it then took
  it as arrived at once and counted it as a second shuttle at its next sensor. Fixed in `pge_orchestrator` 0.3.0 (the
  call back waits for both); a Gazebo run without window, with the fake cell for the arm, then went through the whole
  cycle: CALLING_SHUTTLE 36 s, CIRCULATING 35 s;
- 10/12/2026, with `montrac_gz_hardware` 0.2.0 and `pge_orchestrator` 0.3.0: one shuttle tracked, then
  SHUTTLE_CALL_FAILED after 90 s. START came just after the free shuttle passed ST20 open: the supervision turned A11
  under it for MR1 and it derailed (see "No switch turns under a shuttle" in [`montrac/`](../montrac/README.md),
  fixed in `montrac_conveyor` 0.3.0). In Gazebo, the same START 0.6 s after the shuttle passed PS20 then gave a full
  cycle: CALLING_SHUTTLE 39 s (one more loop), CIRCULATING 35 s.

10/12/2026, with `montrac_conveyor` 0.3.0, mock arm: full cycle PASSED (228.8 s: CALLING_SHUTTLE 9.9 s, LOADING
107.7 s, CIRCULATING 30.4 s, UNLOADING 80.7 s). Then everything in Gazebo, in the twin's Room 315, and the launch of the
real cell (above).

Real cell, 10/12/2026 (robot PC, `real_cell.launch.py`, one shuttle, START YR1 -> MR2 -> YR3):

- first run: VERIFYING 0.1 s, CALLING_SHUTTLE 8.6 s (P2, CPI7), LOADING 99 s at speed scaling 0.05 (every motion done;
  the gripper did not close); CIRCULATING stopped after 20 s with TRANSPORT_FAILED: the shuttle left P2 and went
  through P1, whose sensors do not see it, and the supervision counted it twice. Before it, a START refused in
  VERIFYING with NOT_READY: the controller was in alarm (PULSE LIMIT), cleared on the teach pendant;
- with `faulty_sensors:=PS22,CPI8` (`montrac_conveyor` 0.5.0): **whole cycle to the end**. CALLING_SHUTTLE 8.7 s
  (shuttle from the central loop to P2), LOADING about 88 s, CIRCULATING 27.2 s (the shuttle followed through P1,
  round the central loop and back to P2, counted once), then UNLOADING and DONE.

First release presentation, 11/12/2026 (robot PC, `real_cell.launch.py` with `faulty_sensors:=PS22,CPI8`, START from
the HMI): the first START was refused (NOT_READY) because the key was not on REMOTE when the cell was launched, so the
arm had not started; after RESET a second START was refused the same way (RESET does not start the arm again, see
"If the arm did not start" above). After a new launch, a whole cycle, then a second one; then everything powered off
(Montrac, arm) and started again: a third cycle, also to the end.

Still to do on the real cell: the time of each state measured to set the timeouts (the values of
`config/orchestrator.yaml` are first values), the gripper, MR1 once the sensors of P1 are repaired.

## Limits

- One zone (right), one shuttle recommended: with three shuttles the team supervision loses track of them in
  simulation (see "What the simulation shows about the supervision" in [`montrac/`](../montrac/README.md)).
- DONE goes back to IDLE without an acknowledgement of the operator.
- RESET does not start the arm again. When the start of the arm failed at launch (key not on REMOTE...), the operator
  starts it by hand ("If the arm did not start" above) or relaunches the cell. Possible fix, not done: `start_arm.py`
  stays running after a refusal and offers a service that starts the arm again (positions checked,
  `start_point_queue_mode`, `arm_controller` active); the orchestrator calls it on RESET, or from an "Arm on" button of
  the HMI through the orchestrator, when `arm_controller` is inactive. It stays an explicit operator action, so the
  servos still never come on by themselves.
- No camera: a step that returns true was executed without an error report; nothing checks that the cube was
  grasped or stayed on the shuttle.
- The HMI is not part of this package: it is [`hmi/`](../hmi/README.md) (`pge_hmi`), which uses the services and the
  topic above.
