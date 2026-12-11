# mfja_yaskawa: Yaskawa HC10 / HC10DT of Room 315

Description, controllers and Gazebo simulation of the two Yaskawa arms of the MFJA Room 315 cell.
The simulated arms offer **the same ROS 2 interface as the real ones**, which run the vendor driver
MotoROS2 ([aip-primeca-occitanie/mfja_ros2_yaskawa](https://github.com/aip-primeca-occitanie/mfja_ros2_yaskawa)):
same namespaces, joint names, action, services and status topic. Client code (scripts, MoveIt)
written for the real robots therefore runs unchanged against the simulation.

They replace the Yaskawa models of the `mfja_3rd_floor_gz` twin (branch `INTERNSHIP-ALI-2026`),
following the organisation of the MOTKIN example (course notes, ch. 22–23).

| Package | Content |
|---|---|
| `mfja_yaskawa` | Metapackage, this documentation |
| `mfja_yaskawa_description` | Root files `robots/hc10_robot.urdf.xacro` and `robots/hc10dt_robot.urdf.xacro`, arm macros and meshes from Yaskawa's ROS 2 support package, `ros2_control/` (joints, real arms, mock hardware, gripper), `gazebo/` (gz_ros2_control), `show.launch.py` |
| `mfja_yaskawa_bringup` | Controller configuration shared by all modes, launch with mock hardware (no simulator), launch of the real arms on ros2_control, MoveIt launch, scripts `move_joint.py`, `gripper.py`, `wait_motoros2.py` and `start_arm.py` |
| `mfja_yaskawa_gazebo` | Gazebo launches (empty world or the running twin), cell file |
| `mfja_yaskawa_gz_hardware` | Gazebo hardware system with the ros2_control interfaces of the real arms (C++ plugin loaded by gz_ros2_control) |
| `mfja_yaskawa_motoros2_sim` | Imitation of the MotoROS2 interface in front of the simulated controllers |
| `mfja_yaskawa_pick_place` | Montrac cycle of the right HC10 (operator, table, Montrac station, table) at taught places, through MoveIt, `arm_controller` and `gripper_controller`; the same pick and place as an action for the orchestrator (`pick_place_server`) |
| `mfja_yaskawa_interfaces` | Action `PickPlace` offered to the other blocks of the cell |

Real cell: left = HC10DT, white covers, namespace `yaskawa_LEFT`;
right = HC10, blue covers, namespace `yaskawa_RIGHT`.

## Same controllers in simulation and on the real arms

The client asked for a simulation as close as possible to the real robots, with the same controllers.
Following the MOTKIN example of the course notes (ch. 22–23), one xacro argument chooses the hardware,
and everything above it is shared:

```
                                 one controller configuration          hardware chosen in the xacro
client code ──▶ arm_controller      (joint_trajectory_controller) ──▶  gz_sim:=true             Gazebo (mfja_yaskawa_gz_hardware)
(move_joint.py, gripper_controller  (forward command, gripper)        use_mock_hardware:=true  mock (rehearses the real arm)
 gripper.py,    joint_state_broadcaster                               use_real_hardware:=true  MotoROS2 hardware interface
 MoveIt)                                                                                        + GPIOSystem (gripper)
```

**Identical everywhere:** the ros2_control interfaces of the hardware (per joint: commands position and
velocity, states position and velocity; gripper GPIO `init`, `open`, `close`), the controllers and their
settings (one file, `config/yaskawa_controllers.yaml`: 50 Hz, tolerances, gripper requests), the topics
and actions of the controllers
(`<ns>/arm_controller/follow_joint_trajectory`, `<ns>/gripper_controller/commands`,
`<ns>/joint_state_broadcaster/joint_states`), and the scripts. `<ns>/joint_states` is published by
MotoROS2 on the real arms and by its imitation (`mfja_yaskawa_motoros2_sim`) in simulation.

**What changes with the hardware:**

| | Gazebo | Mock | Real arm |
|---|---|---|---|
| Hardware system | `mfja_yaskawa_gz_hardware/YaskawaGazeboSystem` | `mock_components/GenericSystem` | `motoros2_hw_interfaces/MotoROS2HardwareInterface` |
| Joint motion | velocity command + correction of the position error, in the physics engine | the state is the command | the robot controller follows the points queued in MotoROS2 |
| Gripper GPIO | commands copied to the states | commands copied to the states | `GPIOSystem` (MotoROS2 IO services) |
| Clock | simulated (forced by the Gazebo plugin) | wall clock | wall clock |

**Why our own Gazebo hardware system.** The MotoROS2 hardware interface requires a position and a velocity
command per joint: each point it queues in MotoROS2 carries both, and MotoROS2 uses the velocities to move
smoothly between points. The default Gazebo system of gz_ros2_control (`gz_ros2_control/GazeboSimSystem`)
cannot take both: when a joint receives both, it applies the velocity alone and ignores the position.
`mfja_yaskawa_gz_hardware` is a custom simulation plugin for gz_ros2_control (the mechanism described in
the gz_ros2_control documentation; the MOTKIN example of the course does the same with its own Gazebo
system). It takes exactly the interfaces of the real arms and checks them when it starts. For each joint it
applies the commanded velocity plus a correction of the position error (`position_gain`, 10 1/s, set in
`gazebo/yaskawa_gazebo.urdf.xacro`), as the robot controller follows the points it receives. Joints whose
commands are not claimed by a controller are held still, as the brakes hold the real arms. The gripper
GPIO copies each command to its state, like the mock: `gripper.py` works in Gazebo, but the fingers
themselves are not simulated.

**Same start-up.** In every mode `arm_controller` is loaded inactive (launch argument
`activate_arm_controller`, default `false`) and the arm does not move until a MotoROS2 motion mode is
started. MotoROS2 has two modes, and only one can be active at a time:

| | Trajectory mode | Point-queue mode |
|---|---|---|
| Started by | `start_traj_mode` | `start_point_queue_mode` |
| Used by | MotoROS2's own `<ns>/follow_joint_trajectory` (scripts and MoveIt of `mfja_ros2_yaskawa`) | `arm_controller` through ros2_control (`move_joint.py`, our launches) |
| Then | send the trajectory | activate `arm_controller` by hand |
| Refused in this mode | `start_point_queue_mode` | `start_traj_mode`, and goals sent to `<ns>/follow_joint_trajectory` |
| Stop | `stop_traj_mode` | deactivate `arm_controller`, then `stop_traj_mode` |

The MotoROS2 imitation (`mfja_yaskawa_motoros2_sim`) applies these rules with the MotoROS2 result codes.
Two differences remain, both due to the simulation:

- In trajectory mode the real MotoROS2 executes the trajectory itself, without ros2_control. In
  simulation the trajectory goes through `arm_controller`, so `start_traj_mode` activates it and
  `stop_traj_mode` deactivates it again. The tools of `mfja_ros2_yaskawa` therefore run unchanged.
- A simulated arm cannot refuse a command: if `arm_controller` is activated without
  `start_point_queue_mode`, the simulated arm still moves, whereas the real arm refuses every point.
  On the real arm, the hardware interface also keeps sending the last point after `arm_controller` is
  deactivated, so its launch must be stopped (Ctrl+C) before `stop_traj_mode` is accepted.

While `arm_controller` is inactive, the joints are held where they are: by the brakes on the real arms,
by the Gazebo plugin (`hold_joints`, on by default) and by the mock hardware in simulation.

## Interface (identical in simulation and on the real robots)

In the namespace of each robot (`/yaskawa_LEFT/...`, `/yaskawa_RIGHT/...`):

| Name | Type | Role |
|---|---|---|
| `follow_joint_trajectory` | action `control_msgs/action/FollowJointTrajectory` | Execute a trajectory |
| `joint_states` | topic `sensor_msgs/msg/JointState` | Joints `joint_1` … `joint_6` |
| `robot_status` | topic `industrial_msgs/msg/RobotStatus` | Mode, servos, motion, errors |
| `start_traj_mode` | service `motoros2_interfaces/srv/StartTrajMode` | Servos on, trajectory mode (needed before `follow_joint_trajectory`) |
| `start_point_queue_mode` | service `motoros2_interfaces/srv/StartPointQueueMode` | Servos on, point-queue mode (needed before activating `arm_controller`) |
| `stop_traj_mode` | service `std_srvs/srv/Trigger` | Leave the active mode |
| `reset_error` | service `motoros2_interfaces/srv/ResetError` | Clear errors |
| `read_single_io`, `write_single_io` | services `motoros2_interfaces/srv/ReadSingleIO`, `WriteSingleIO` | Controller IO (gripper requests) |
| `tf`, `tf_static` | topics | Transforms of the arm |

Rules applied in simulation as MotoROS2 does: one motion mode at a time (see "Same start-up" above);
`follow_joint_trajectory` only in trajectory mode, so `start_traj_mode` first; 2 to 200 points;
all six joints; positions and velocities in every point; strictly increasing times; zero final
velocity; first point equal to the current position. As on the real robots, a trajectory starts as
soon as it is received (`header.stamp` is ignored). A refused goal returns the MotoROS2 code
(for example `-100202`: too many points; `-100106`: servos off, call `start_traj_mode`;
`-100209`: wrong mode, point-queue mode is active).

Gripper: on the real robots a background job opens, closes or initialises the gripper when
OT#101, OT#102 or OT#100 goes from 0 to 1; these outputs are written with `write_single_io` at
addresses 10134, 10135, 10133 (open and close checked on the right arm). The MotoROS2 imitation stores
the values and logs the request; see also the section "Gripper" below.

## Install and build

The workspace is described in the [root README](../../README.md): the external repositories,
including the MotoROS2 message definitions (not in apt), are pinned in `pge.repos`.

```bash
cd ~/mfja_ws
vcs import --skip-existing --input src/PGE/pge.repos src/
rosdep install --from-paths src/PGE src/motoros2_client_interface_dependencies src/yaskawa-global src/ros-industrial src/motoros2_hw_interfaces --ignore-src -y
colcon build --symlink-install --packages-select motoros2_hw_interfaces --cmake-args -DBUILD_TESTING=OFF
colcon build --symlink-install --packages-up-to mfja_yaskawa
source install/setup.bash
```

Before the first build of `motoros2_hw_interfaces`, apply its local patch
([`patches/motoros2_hw_interfaces`](../../patches/motoros2_hw_interfaces/README.md)).

Sourcing the workspace adds the description to `GZ_SIM_RESOURCE_PATH` so that Gazebo finds the meshes.

## Test step by step

1. **Model only (RViz, joint sliders):**
   ```bash
   ros2 launch mfja_yaskawa_description show.launch.py robot_model:=hc10dt
   ```
2. **Mock hardware (no simulator, wall-clock time):**
   ```bash
   ros2 launch mfja_yaskawa_bringup yaskawa_mock.launch.py robot_model:=hc10
   ```
3. **Gazebo, empty world, both arms:**
   ```bash
   ros2 launch mfja_yaskawa_gazebo yaskawa_gazebo.launch.py
   ```
4. **Inside the twin** (started without its own Yaskawa models, same Gazebo partition):
   ```bash
   ros2 launch mfja_3rd_floor_bringup room_315_only.launch.py robots:=none gz_partition:=pge
   ros2 launch mfja_yaskawa_gazebo yaskawa_gazebo.launch.py start_gazebo:=false gz_partition:=pge
   ```
   Run the second command once the Gazebo window shows the room: a model spawned while the GUI is
   still starting is not drawn. Start the simulation (play button) if Gazebo opens paused. Full floor:
   add `world_name:=mfja_3rd_floor`.

Same commands as on the real robots (replace `yaskawa_RIGHT` by `yaskawa_LEFT` for the other arm):

```bash
ros2 topic echo --once /yaskawa_RIGHT/robot_status
ros2 service call /yaskawa_RIGHT/start_traj_mode motoros2_interfaces/srv/StartTrajMode {}
ros2 action send_goal /yaskawa_RIGHT/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6], points: [
    {positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 0}},
    {positions: [0.5, 0.3, 0.4, 0.0, -0.5, 0.0], velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 4}}]}}"
ros2 service call /yaskawa_RIGHT/write_single_io motoros2_interfaces/srv/WriteSingleIO "{address: 10134, value: 1}"
ros2 service call /yaskawa_RIGHT/stop_traj_mode std_srvs/srv/Trigger {}
```

The first point must be the current position (all zeros right after launch).

Through ros2_control, as on the real arms in [ros2_control mode](#real-robots-on-ros2_control-motoros2_hw_interfaces):

```bash
ros2 service call /yaskawa_RIGHT/start_point_queue_mode motoros2_interfaces/srv/StartPointQueueMode {}
ros2 control switch_controllers -c /yaskawa_RIGHT/controller_manager --activate arm_controller
ros2 run mfja_yaskawa_bringup move_joint.py --robot right --joint 6 --delta 0.1 --back
ros2 control switch_controllers -c /yaskawa_RIGHT/controller_manager --deactivate arm_controller
ros2 service call /yaskawa_RIGHT/stop_traj_mode std_srvs/srv/Trigger {}
```

For quick tests in simulation only, `activate_arm_controller:=true` on the launch starts `arm_controller`
active.

## Using the real-robot tools against the simulation

The tools of [mfja_ros2_yaskawa](https://github.com/aip-primeca-occitanie/mfja_ros2_yaskawa), used on the
real robots, run unchanged against steps 2 to 4. This is the acceptance test of the simulation.

**Trajectory script, real-robot mode** (without `--sim`), with the simulation of step 3 running.
Build `mfja_motoman_hc10` without `--symlink-install`: its scripts are not marked executable in its
repository, so only the copy made at install time can be run.

```bash
colcon build --packages-select mfja_motoman_hc10
source install/setup.bash
export TRAJ_PATH=~/mfja_ws/src/mfja_ros2_yaskawa/mfja_motoman_hc10/trajectories
ros2 run mfja_motoman_hc10 execute_trajectory.py $TRAJ_PATH/test_right_1.csv --robot right
ros2 run mfja_motoman_hc10 execute_trajectory.py $TRAJ_PATH/trajectory.csv --robot left
```

Expected, for each arm: "Trajectory Executor for REAL hardware", trajectory mode enabled,
"Lead-In execution SUCCESSFUL", "Main CSV Trajectory execution SUCCESSFUL", then `stop_traj_mode`.
`test_right_1.csv` is meant for the HC10 (right) and `trajectory.csv` for the HC10DT (left): their
joint 3 values only fit the range of the matching arm.

**MoveIt, real-robot mode** (needs MoveIt 2: `sudo apt install ros-jazzy-moveit`): use the mock
launch, because this MoveIt launch runs on wall-clock time, and let MoveIt publish the TF:

```bash
colcon build --symlink-install --packages-up-to motoman_hc10_moveit_config motoman_hc10_support --packages-skip mfja_motoman_hc10
ros2 launch mfja_yaskawa_bringup yaskawa_mock.launch.py robot_model:=hc10 publish_robot_tf:=false
ros2 launch motoman_hc10_moveit_config demo_mfja.launch.py robot:=right hardware:=real
```

## Real robots on ros2_control (motoros2_hw_interfaces)

The real arms can run on the same `joint_trajectory_controller` as the simulation. The hardware
plugin [`motoros2_hw_interfaces`](https://github.com/b-robotized/motoros2_hw_interfaces) runs on the
PC: it reads `<ns>/joint_states` from MotoROS2 and sends the command of every control cycle to the
MotoROS2 service `<ns>/queue_traj_point` (point-queue mode). Nothing is installed on the robot
controller. Trajectories are no longer limited to 200 points.

| | Simulation | Real arm, ros2_control |
|---|---|---|
| Launch | `yaskawa_gazebo.launch.py`, `yaskawa_mock.launch.py` | `yaskawa_real.launch.py` |
| Controllers file | `config/yaskawa_controllers.yaml` | the same |
| Command interfaces | position + velocity | the same (required by the plugin) |
| Trajectory action | `<ns>/arm_controller/follow_joint_trajectory` | the same |
| Gripper | `gripper_controller`; commands copied to the states | `gripper_controller` + `GPIOSystem` |
| `<ns>/joint_states` | MotoROS2 imitation (from `<ns>/joint_state_broadcaster/joint_states`) | MotoROS2 (ros2_control republishes it on `<ns>/joint_state_broadcaster/joint_states`) |

On the PC that drives the robots, these packages live in their own workspace, built and used in a
shell that loads ROS only: see "Workspace on the PC that drives the robots" in the [root README](../../README.md).

In this mode MotoROS2's own `follow_joint_trajectory` refuses goals: do not run the scripts of
`mfja_ros2_yaskawa` or its MoveIt launch at the same time. `move_joint.py` works in both cases.

### Procedure, one arm at a time

Before starting: the platform manager has agreed to the test, the teach pendant is in hand with its
emergency stop, the key is on REMOTE, nobody is in the arm's reach, and the micro-ROS agent runs.
Commands for the right arm; for the left one use `robot_model:=hc10dt`, `yaskawa_LEFT` and `--robot left`.

0. **Rehearsal in simulation first** (no robot): the mock follows the same start-up as the real arm.
   On a PC connected to the robots, use another ROS domain in both terminals, so that the mock arm and
   the real one, which share the same names, never meet:
   ```bash
   export ROS_DOMAIN_ID=42
   ros2 launch mfja_yaskawa_bringup yaskawa_mock.launch.py robot_model:=hc10
   ```
   ```bash
   export ROS_DOMAIN_ID=42
   ros2 service call /yaskawa_RIGHT/start_point_queue_mode motoros2_interfaces/srv/StartPointQueueMode {}
   ros2 control switch_controllers -c /yaskawa_RIGHT/controller_manager --activate arm_controller
   ros2 run mfja_yaskawa_bringup move_joint.py --robot right --joint 6 --delta 0.1 --back
   ```
   Then close both terminals: the next steps run in the robots' domain.
1. **MotoROS2 answers** (joints named `joint_1` … `joint_6`, both services listed):
   ```bash
   ros2 topic echo --once /yaskawa_RIGHT/joint_states
   ros2 service list | grep -E "yaskawa_RIGHT/(start_point_queue_mode|queue_traj_point)"
   ```
2. **ros2_control without motion** (`arm_controller` is loaded inactive, nothing is sent):
   ```bash
   ros2 launch mfja_yaskawa_bringup yaskawa_real.launch.py robot_model:=hc10
   ros2 control list_hardware_components -c /yaskawa_RIGHT/controller_manager
   ros2 control list_controllers -c /yaskawa_RIGHT/controller_manager
   ros2 topic echo --once /yaskawa_RIGHT/joint_state_broadcaster/joint_states
   ```
   The hardware component is `active`, `joint_state_broadcaster` active, `arm_controller` inactive,
   and the broadcaster's positions are those of `/yaskawa_RIGHT/joint_states` (not all zeros).
3. **Point-queue mode** (servos on, still no motion):
   ```bash
   ros2 service call /yaskawa_RIGHT/start_point_queue_mode motoros2_interfaces/srv/StartPointQueueMode {}
   ```
   Expected `result_code` value 1 (READY). Otherwise read the message and `robot_status`
   (`reset_error` clears alarms).
4. **Activate the controller**: the arm holds its position and must not move.
   ```bash
   ros2 control switch_controllers -c /yaskawa_RIGHT/controller_manager --activate arm_controller
   ros2 topic list | grep write_stats
   ros2 topic echo <write_stats topic listed above>
   ```
   `write_stats` counts the points sent and refused; failures should stay close to 0 %.
5. **Small motion** of the last joint, then back:
   ```bash
   ros2 run mfja_yaskawa_bringup move_joint.py --robot right --joint 6 --delta 0.1 --back
   ```
   Then other joints with small angles. Ctrl+C cancels the goal and the arm stops.
   More than 200 points: add `--points 300`.
6. **Stop**:
   ```bash
   ros2 control switch_controllers -c /yaskawa_RIGHT/controller_manager --deactivate arm_controller
   # Ctrl+C on the launch, then:
   ros2 service call /yaskawa_RIGHT/stop_traj_mode std_srvs/srv/Trigger {}
   ```

After an emergency stop or a MotoROS2 alarm: deactivate `arm_controller`, call `reset_error`, then
`start_point_queue_mode`, then activate `arm_controller` again. MotoROS2 refuses a first point that is
not the current position, so the arm cannot jump to an old command.

Steps 1, 3 and 4 also exist as two scripts, used by the launch of the whole real cell (`pge_bringup`,
[orchestrator README](../../orchestrator/README.md)) and by the Gazebo cycle:

```bash
ros2 run mfja_yaskawa_bringup wait_motoros2.py --robot right    # before the launch of step 2
ros2 run mfja_yaskawa_bringup start_arm.py --robot right        # after it
```

`wait_motoros2.py` waits until `/yaskawa_RIGHT/joint_states` arrives (a reminder every 15 s of what to check), then
prints the joints and `robot_status`. `start_arm.py` checks that the broadcaster's positions are those of MotoROS2
(within 0.01 rad, the check of step 2), calls `start_point_queue_mode` once and, on READY only, activates
`arm_controller`. Another answer is printed with its reason and nothing is retried, so the servos never come on later
by themselves. With `--stay` it keeps running and, on Ctrl+C of its launch, calls `stop_traj_mode` once ros2_control
no longer sends points (step 6).

The control loop runs at 50 Hz (one MotoROS2 service call per cycle). If `write_stats` shows almost no
failures, 100 Hz can be tried (`update_rate` in `config/yaskawa_controllers.yaml`, which also sets the
simulation rate).

### Plan and execute in RViz (MoveIt)

`launch/yaskawa_moveit.launch.py` starts MoveIt and RViz on our `arm_controller`: a motion planned in RViz is
executed through `<ns>/arm_controller/follow_joint_trajectory`, as any other trajectory of this setup. The
planning model (URDF, SRDF, kinematics, joint limits, RViz layout) is the one of `motoman_hc10_moveit_config`
(repository `mfja_ros2_yaskawa`), reused unchanged; `config/moveit_controllers.yaml` replaces only its
execution, which uses MotoROS2's own action. MoveIt and that package are in the robot PC's own workspace, so
this launch runs by its path in a normal terminal, while the arm runs in a `pge_shell.sh` terminal:

1. Bring-up as above: `yaskawa_real.launch.py`, `start_point_queue_mode`, activation of `arm_controller`.
2. Normal terminal:
   ```bash
   ros2 launch ~/pge_ws/src/PGE/yaskawa/mfja_yaskawa_bringup/launch/yaskawa_moveit.launch.py robot:=right
   ```
3. In the MotionPlanning panel: velocity and acceleration scaling at 0.10; a small change of one joint in the
   Joints tab; Plan, check the preview, Execute.
4. Stop as above (deactivate `arm_controller`, Ctrl+C the arm launch, `stop_traj_mode`).

In simulation with the mock, leave the TF to the MoveIt launch (`publish_robot_tf:=false` on the arm). With the arm
in Gazebo, add `use_sim_time:=true` (the controllers run on Gazebo's clock), and `twin:=true` when the arm is in the
twin's Room 315: MoveIt then plans with `config/moveit_twin/yaskawa_RIGHT_twin.urdf.xacro`, the same arm and gripper
with the twin's table, rail and cell frame around it, because the twin does not place them as the real cell has them
(right arm only). `rviz:=false` runs without the window. The launch of the whole cycle in Gazebo
([`orchestrator/`](../../orchestrator/README.md), `pge_gazebo`) sets these options. MoveIt and `motoman_hc10_moveit_config` are needed, built as in
[Using the real-robot tools against the simulation](#using-the-real-robot-tools-against-the-simulation):

```bash
ros2 launch mfja_yaskawa_bringup yaskawa_mock.launch.py robot_model:=hc10 publish_robot_tf:=false
ros2 service call /yaskawa_RIGHT/start_point_queue_mode motoros2_interfaces/srv/StartPointQueueMode {}
ros2 control switch_controllers -c /yaskawa_RIGHT/controller_manager --activate arm_controller
ros2 launch mfja_yaskawa_bringup yaskawa_moveit.launch.py robot:=right
```

### Gripper

On each arm, a background job of the robot controller drives the gripper from three general-purpose
outputs: OT#100 init, OT#101 open, OT#102 close (MotoROS2 IO addresses 10133, 10134, 10135). The
gripper reacts when an output goes from 0 to 1; going back to 0 does nothing, and the job never resets
the outputs. A command is therefore a pulse (checked on the right arm on 25/11/2026 for open and close).

In ros2_control the gripper is a GPIO named `gripper` with interfaces `init`, `open`, `close`:
`motoros2_hw_interfaces/GPIOSystem` on the real arms (outputs read and written through
`read_single_io` / `write_single_io`, 10 Hz); in the mock and in Gazebo, each command is copied to its
state.
`gripper_controller` (`forward_command_controller/MultiInterfaceForwardCommandController`, data
`[init, open, close]`) writes the requests; it writes nothing until a command is published.
`gripper.py` sends one request as a pulse and checks each step on the states read back:

```bash
ros2 run mfja_yaskawa_bringup gripper.py --robot right close
ros2 run mfja_yaskawa_bringup gripper.py --robot right open
```

The robot group must be selected on the teach pendant (Shift + Robot) for the gripper to work. There is
no feedback of the gripper position yet: the states are the requests read back from the outputs. In
Gazebo the gripper requests go through the same interfaces, but the fingers are not simulated.

Open on the right arm: since 8/12/2026 the requests are read back at 1 but the fingers do not move (also in the
first J1 run of 10/12/2026), and `GPIOSystem` logs "Failed to read single IO '10133'" (sometimes '10134') every few
tenths of a second. To look into on the controller side: robot group selection after teaching, the job
`gestion_pince`, the effect of `init` (OT#100).

## Montrac cycle on the right arm

`mfja_yaskawa_pick_place` moves a 50 mm cube between the operator, the table and the Montrac with the right
HC10. The same program runs with mock hardware (RViz) and on the real arm: it only talks to MoveIt, to
`arm_controller` and to `gripper_controller`, which are the same in every mode ("Same controllers in
simulation and on the real arms" above).

```bash
ros2 run mfja_yaskawa_pick_place pick_place --table YR1 --montrac MR2 --back YR3
```

| Phase | What the arm does | Ends at |
|---|---|---|
| 1. preparation | goes to the handover pose and opens; the operator puts the cube between the fingers and presses Enter; the arm closes and puts the cube on table spot `--table` | home |
| 2. pick and place one | takes the cube on `--table`, carries it through home and puts it on the shuttle at Montrac station `--montrac` | home |
| 3. pick and place two | takes the cube back on `--montrac`, carries it through home and puts it on table spot `--back` | home |

The places are named in `config/montrac_cycle.yaml` (`YR1`, `YR2`, ... on the table, `MR1`, `MR2` at the Montrac),
so the start and end of the cube are chosen at launch, and a new place is a new line of the file. The names are those
of the orchestrator and of the Montrac: `YR<n>` = table spot n of the Yaskawa Right, `MR<n>` = station n of the Montrac
Right, at post P<n> of the conveyor (the places were called T1-T3 and M1-M2 until 9/12/2026, with the same taught
values). Post P2 is the one closer to the arm, P1 the next one: M1, taught at the closer post, is MR2, and M2 is MR1
(exchanged on 10/12/2026, once the Montrac had stopped a shuttle at each post). The shuttle
is assumed to be stopped at the station: **the program does not check it**, the operator does. With
`--skip-handover` the cube is already on `--table` and phase 1 only brings the arm home. This replaces the
pick and place between two table stations ported from the team's Gazebo program (commit `45b131e`), whose cube
never went to the Montrac.

Motions at each place:

| Stage | Motion |
|---|---|
| approach | direct joint motion to the pose `approach_height_m` (85 mm) above the place; the taught joints seed the inverse kinematics |
| descend / lower | straight vertical line down to the grasp pose / to `release_clearance_m` (3 mm) above it |
| grasp / release | gripper request `close` / `open`, as pulses |
| lift / retract | straight vertical line back to the approach pose |
| home, handover | direct joint motion to the taught joints (home is also the way between table and Montrac) |

Choices, and why:

- **Places taught as joints.** Each place is the joint positions of the arm holding the open gripper around the
  cube on the real cell, gripper pointing down, at the grasp height ([Teach the places](#teach-the-places)). The
  program grasps and releases exactly there: an error on the TCP length or on the cell model does not move the
  cube. The joints also seed the inverse kinematics, so the arm keeps the taught configuration (elbow, wrist).
  Values not taught yet (`taught: false`) come from the planning model and only serve the test with mock
  hardware; the program warns when it uses one.
- **Direct joint motions between poses.** Between home, handover and the poses above the places, the arm makes
  a point to point motion, as one programmed on the pendant: MoveIt plans it and checks it for collisions, and
  the program refuses a plan that leaves the straight line in joint space by more than 0.01 rad, so the path
  stays predictable. Long straight lines of the TCP are avoided: between two places joint 5 may change sign,
  and a straight line then crosses the wrist singularity (joints 4 and 6 aligned), where MoveIt's inverse
  kinematics stops and joints 4 and 6 would have to turn fast (seen with mock hardware on 7/12/2026). The
  vertical lines near a place cross joint 5 = 0 without moving joints 4 and 6.
- **The cube is carried through home.** The direct joint motion between a table spot and a Montrac station passes
  over the other station: with mock hardware (8/12/2026) MoveIt found the path, then its final check found a finger
  touching the block of the farther station on the way to the closer one (`ValidateSolution`, contact between
  `mors_link1` and `ergots2_link`). Through home, the arm reaches each station from above: for every taught place,
  the gripper and the cube stay at least 79 mm from the station blocks and the rail and 103 mm above the table
  (computed on the planning model). When MoveIt refuses a plan, its terminal says why.
- **Speed.** `speed_scaling` is 0.05 (5 % of the joint velocity and acceleration limits). At 0.10 the safety unit of
  the robot controller stopped the real arm twice on the motion from above YR1 to home (pendant: "SPEED LIMIT
  (FUNCTIONAL SAFETY)", drives off, `arm_controller` aborted): several joints turn together with the arm
  stretched, and the planned gripper speed reaches 160-180 mm/s there, against 110-135 mm/s on the motions that
  passed. The safety unit measures the real motion, which can be faster than the plan for short moments; at 0.05
  every motion stays below about 90 mm/s, and the whole cycle passed on the real arm (8/12/2026). The limit
  itself is a setting of the platform (value and monitored points to confirm with the platform manager).
- **Execution through `arm_controller`.** MoveIt sends each motion to `<ns>/arm_controller/follow_joint_trajectory`
  (`config/moveit_controllers.yaml` of `mfja_yaskawa_bringup`). On the real arm this is point-queue mode
  through `motoros2_hw_interfaces`: no 200-point limit, and the same controller as with mock hardware.
  MotoROS2's own trajectory action is not used: it refuses goals in point-queue mode and bypasses ros2_control.
- **Gripper through `gripper_controller`.** The requests are pulses, read back on
  `<ns>/joint_state_broadcaster/dynamic_joint_states`, as in `gripper.py`. On the real arm they reach the
  MotoROS2 outputs through `GPIOSystem`; with mock hardware the commands are copied to the states. Nothing
  writes the MotoROS2 outputs directly, so `GPIOSystem` stays their only writer.
- **MoveIt model of the real cell.** Planning uses `motoman_hc10_moveit_config` (real gripper, table and Montrac
  rail) through `launch/yaskawa_moveit.launch.py`. The cube is a collision object of the planning scene,
  attached to the tool while it is carried; it may touch the fingers and its supports (`collision` in the
  configuration: the table, the rail and station blocks of the Montrac; the shuttle is not in the model),
  nothing else. Its centre is drawn at the TCP, 152 mm along the z axis of `tool0` (`tcp_offset_m`), 8 mm above
  the fingertips of the model.
- **Frames without TF.** `move_group` expresses poses in the model frame of the planning model (`world`) and
  needs TF for any other frame. The TF of the arm is published in its namespace, where `move_group` does not
  listen: a pose sent in `base_link` is refused with code -21 (`FRAME_TRANSFORM_FAILURE`). The program
  therefore asks MoveIt once for the pose of `base_link` in the model frame (forward kinematics, no TF involved)
  and converts the poses it sends to `compute_ik` and `compute_cartesian_path` and receives from `compute_fk`.
  The launch file and the planning model stay unchanged, and RViz keeps working as before.
- **Checks.** The program refuses to start unless MotoROS2 reports motion possible and `arm_controller` and
  `gripper_controller` are active; it never changes the robot's mode itself. After each motion it compares the
  measured position with its target (TCP within 9 mm near a place, joints within 0.01 rad at home and
  handover): an arm that did not follow stops the run instead of being reported as a success. Ctrl+C cancels
  the motion in progress.

### Teach the places

On the real cell, with the micro-ROS agent running and the teach pendant in TEACH mode (nothing from ROS
moves the arm), bring the arm to each pose with the pendant, then print its configuration line:

```bash
ros2 run mfja_yaskawa_pick_place teach home                 # pose after each phase
ros2 run mfja_yaskawa_pick_place teach handover             # where the operator gives the cube
ros2 run mfja_yaskawa_pick_place teach YR1 --kind table      # a table spot
ros2 run mfja_yaskawa_pick_place teach MR1 --kind montrac    # a Montrac station, shuttle stopped there
```

For a place, put the cube where it must be, gripper pointing straight down, fingers open around the cube at the
height where they grasp it (fingertips about 1 cm above the support), faces of the cube parallel to the
fingers. Keep the same arm configuration for every pose. Paste each printed line under `poses:` or `places:`
in `config/montrac_cycle.yaml`, then rebuild the package (the file is installed with it). `teach` only reads
the joint states (median of 20 samples) and warns if the arm moved during the reading.

### Run it

**With mock hardware** (three terminals, MoveIt and `motoman_hc10_moveit_config` built as in
[Using the real-robot tools against the simulation](#using-the-real-robot-tools-against-the-simulation)):

```bash
ros2 launch mfja_yaskawa_bringup yaskawa_mock.launch.py robot_model:=hc10 publish_robot_tf:=false
```
```bash
ros2 service call /yaskawa_RIGHT/start_point_queue_mode motoros2_interfaces/srv/StartPointQueueMode {}
ros2 control switch_controllers -c /yaskawa_RIGHT/controller_manager --activate arm_controller
ros2 launch mfja_yaskawa_bringup yaskawa_moveit.launch.py robot:=right
```
```bash
ros2 run mfja_yaskawa_pick_place pick_place --table YR1 --montrac MR2 --back YR3
```

RViz shows the planned paths and the cube of the planning scene; with mock hardware, press Enter at the handover
without a cube. Each stage prints one JSON line (phase, place, target and measured position, error, trajectory
points) for the test report; 0 trajectory points means the arm was already at the target (for instance after an
interrupted run), which the measured position confirms.

**On the real arm**, after the bring-up of [Procedure, one arm at a time](#procedure-one-arm-at-a-time) up to the
activation of `arm_controller`, and with MoveIt started as in
[Plan and execute in RViz (MoveIt)](#plan-and-execute-in-rviz-moveit): run the program in the MoveIt terminal,
where MoveIt comes from the PC's own workspace, adding this workspace on top of it:

```bash
source ~/pge_ws/install/local_setup.bash
ros2 run mfja_yaskawa_pick_place pick_place --gripper-only
ros2 run mfja_yaskawa_pick_place pick_place --table YR1 --montrac MR1 --back YR1
```

For the whole J1 cycle with the Montrac and the orchestrator, one launch starts the arm, MoveIt, the pick and place
server, the conveyor and the orchestrator: `pge_bringup` ([orchestrator README](../../orchestrator/README.md)).

Before the first real run: teach every pose used, check what the `init` request does (`gripper.start_request`,
use `open` otherwise), make sure a shuttle is stopped at the chosen station, keep the speed scaling at 0.05 and
the teach pendant in hand, and start with `--gripper-only`. The robot group must be selected on the teach pendant
for the gripper (Shift + Robot).

Not covered yet: the left arm. In Gazebo, the cycle runs with the places of `config/montrac_cycle_twin.yaml`
(Montrac stations computed for the twin, see its header) and a kinematic cube, the fingers not being simulated:
`pge_gazebo` in [`orchestrator/`](../../orchestrator/README.md). The call of the shuttle is the orchestrator's job,
with the action below.

### Pick and place action for the orchestrator

`pick_place_server` offers the same pick and place, one per goal, to the orchestrator:

```bash
ros2 run mfja_yaskawa_pick_place pick_place_server
```

| Name (namespace of the arm, `/yaskawa_RIGHT`) | Type | Role |
|---|---|---|
| `pick_place` | action `mfja_yaskawa_interfaces/action/PickPlace` | Goal `pick_station`, `place_station` (two places of the configuration file); result `success`, `message`; feedback `stage`, `place` after each stage |
| `pick_place/check_ready` | service `std_srvs/srv/Trigger` | The checks of the program: motion possible, `arm_controller` and `gripper_controller` active, MoveIt answers |

One goal is what one phase of `pick_place` does, with the same class `Cell`: checks, start request of the gripper,
home, pick at `pick_station`, home, put at `place_station`, home. The orchestrator sends `pick_place(YR1, MR1)` to
load the shuttle and `pick_place(MR1, YR3)` to unload it. The arm is started as for the command-line program
(`start_point_queue_mode`, `arm_controller` active, `yaskawa_moveit.launch.py` running); the server never changes
the robot's mode.

Choices, and why:

- **An action, not a service.** A pick and place lasts minutes: an action reports each stage and can be cancelled,
  which the orchestrator needs for the operator's Stop and for its timeouts.
- **Cancel = stop now.** Cancelling the goal cancels the motion in progress at once, as Ctrl+C does in the program:
  MoveIt stops the trajectory and `arm_controller` holds the arm where it is. A gripper pulse already started is
  finished first (at most a few seconds). The run does not continue: the operator clears the cell and resets.
- **The same code as the program.** The server only adds two hooks to `Cell`: `should_stop()`, checked at every
  wait, and `on_stage()`, called after each stage for the feedback. Everything the program checks (motion possible,
  controllers, positions after each motion) is checked for each goal.
- **One goal at a time.** A goal sent while another runs is refused; a goal with an unknown place, or the same place
  twice, is aborted with the reason in `message`.
- **Two nodes.** The motions run on their own node (`pick_place_cell`), spun by the thread of the goal as in the
  program; the action server and the service run on `pick_place_server` in a multi-threaded executor, so a cancel
  request is received while the goal runs. Ctrl+C on the server cancels a running goal before the server stops.

`test/test_server.py` checks the server with a stand-in for the motions (goals, feedback, cancel, refusals,
`check_ready`); the motions themselves are those tested with the program.

## Still to check on the real robots

See [`docs/yaskawa/real_robot_checks.md`](../../docs/yaskawa/real_robot_checks.md): MotoROS2 configuration of each controller
(namespace, joint names, TF), gripper IO addresses and behaviour, base placement in the room,
speeds. Inertias are placeholders (position control only).

Done on the right arm: motions on ros2_control (25/11/2026), the Montrac cycle at speed scaling 0.05 (8/12/2026) and
the J1 cycle with the orchestrator (10/12/2026, [`orchestrator/`](../../orchestrator/README.md)). Open: the gripper
(above), the speed limit of the safety unit (value and monitored points, from the platform manager), the place MR1 at
post P1, the left arm.
