# PGE Usine 4.0 collaborative: MFJA Room 315

Team repository of the 2026–2027 UPSSITECH SRI PGE (Projet de Grande Envergure): a reconfigurable,
collaborative production cell in Room 315 of the MFJA, built on the existing digital twin and robot
software of the platform rather than from scratch.

## Status on 11/12/2026

The reference scenario J1 runs on the right side of the cell: the right HC10 puts a cube on a shuttle of the right
Montrac, the shuttle makes a loop, the HC10 takes the cube back; the orchestrator drives the cycle and the HMI shows it.

| Where | State |
|---|---|
| Gazebo, in the twin's Room 315 | Whole cycle, one launch (`pge_gazebo`), HMI on top (`pge_hmi`): 176 s on the development laptop (10/12/2026) |
| Real cell, room 315 | Whole cycle, one launch (`pge_bringup`), with station MR2 (`faulty_sensors:=PS22,CPI8`): ran to the end on 10/12/2026, then three cycles started from the HMI on 11/12/2026 |

Open points: the gripper of the real arm (the requests reach the controller, but the fingers did not close on 8/12 and
in the first real run of 10/12), the sensors of post P1 on the real conveyor (station MR1 unusable until they are
repaired), timeouts set from the measured times, RESET that does not start the arm again (orchestrator README), the
left arm.
Details: the orchestrator, Yaskawa and Montrac READMEs and [`docs/yaskawa/`](docs/yaskawa/).

## Repositories

| Repository | Role | Version used | In the workspace |
|---|---|---|---|
| [mbedeniel/PGE](https://github.com/mbedeniel/PGE) (this one) | Team packages and documents | `main` | `src/PGE` |
| [aip-primeca-occitanie/mfja_3rd_floor_gz](https://github.com/aip-primeca-occitanie/mfja_3rd_floor_gz) | Digital twin of the 3rd floor: worlds, Montrac rail simulation, PlanSys2 supervisor | branch `INTERNSHIP-ALI-2026` | `src/mfja_3rd_floor_gz` |
| [aip-primeca-occitanie/mfja_ros2_yaskawa](https://github.com/aip-primeca-occitanie/mfja_ros2_yaskawa) | Real Yaskawa arms through MotoROS2: scripts, MoveIt configuration | `3e158ba` | `src/mfja_ros2_yaskawa` |
| [Yaskawa-Global/motoman_ros2_support_packages](https://github.com/Yaskawa-Global/motoman_ros2_support_packages) | Official Yaskawa robot descriptions | `a77f186` | `src/motoman_ros2_support_packages` |
| [yaskawa-global/motoros2_client_interface_dependencies](https://github.com/yaskawa-global/motoros2_client_interface_dependencies), [motoros2_interfaces](https://github.com/yaskawa-global/motoros2_interfaces), [industrial_core](https://github.com/ros-industrial/industrial_core) (messages only) | MotoROS2 message, service and action definitions | `873b5aa`, `0.2.0`, `d547cdc` | `src/motoros2_client_interface_dependencies`, `src/yaskawa-global/`, `src/ros-industrial/` |
| [b-robotized/motoros2_hw_interfaces](https://github.com/b-robotized/motoros2_hw_interfaces) | ros2_control hardware interface for MotoROS2: real arms on joint_trajectory_controller | `dd1827b` + local patch | `src/motoros2_hw_interfaces` |
| [aip-primeca-occitanie/ros_yaskawa_hc10](https://github.com/aip-primeca-occitanie/ros_yaskawa_hc10) | Former ROS 1 driver setup of the Yaskawa arms | — | Not used (reference only) |

The pinned versions are in [`pge.repos`](pge.repos) (development workspace) and [`pge_real_robots.repos`](pge_real_robots.repos) (PC that drives the robots).

## Workspace setup

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, `python3-vcstool`.

```bash
mkdir -p ~/mfja_ws/src && cd ~/mfja_ws/src
git clone git@github.com:mbedeniel/PGE.git
cd ~/mfja_ws
vcs import --skip-existing --input src/PGE/pge.repos src/
git -C src/motoros2_hw_interfaces switch -c pge/local-fixes
git -C src/motoros2_hw_interfaces apply ../PGE/patches/motoros2_hw_interfaces/0001-declare-realtime-tools-and-trajectory-msgs-dependencies.patch
git -C src/motoros2_hw_interfaces commit -am "build: declare realtime_tools and trajectory_msgs dependencies"
rosdep install --from-paths src/PGE src/mfja_3rd_floor_gz src/motoros2_client_interface_dependencies src/yaskawa-global src/ros-industrial src/motoros2_hw_interfaces --ignore-src -y
colcon build --symlink-install --packages-select motoros2_hw_interfaces --cmake-args -DBUILD_TESTING=OFF
colcon build --symlink-install --packages-up-to motoman_hc10_moveit_config motoman_hc10_support --packages-skip mfja_motoman_hc10
colcon build --symlink-install --packages-up-to mfja_yaskawa montrac pge_gazebo pge_hmi
colcon build --packages-select mfja_motoman_hc10
source install/setup.bash
```

MoveIt 2 comes from apt (`sudo apt install ros-jazzy-moveit`); `motoman_hc10_moveit_config` (from `mfja_ros2_yaskawa`)
is the planning configuration of the HC10 used by the pick and place. `pge_gazebo` brings the orchestrator, the arm,
the Montrac and the packages of the twin it uses; `pge_hmi` is the HMI.

`motoros2_hw_interfaces` is patched (see [`patches/motoros2_hw_interfaces`](patches/motoros2_hw_interfaces/README.md))
and built without its unit tests. `mfja_motoman_hc10` is built without `--symlink-install`: its scripts are not marked executable in
its repository, so only a copy made at install time can be run with `ros2 run`.

The digital twin has its own build and launch instructions in its README. On our machines it runs
with the local patches of [`patches/mfja_3rd_floor_gz`](patches/mfja_3rd_floor_gz/README.md),
applied on a local branch that is never pushed.

## Workspace on the PC that drives the robots

The PC connected to the robots (MFJA, room 315) only needs the real-arm packages: `pge_real_robots.repos`
lists them, MotoROS2 message definitions included. Workspaces already on that PC are left untouched: ours is
a separate workspace, built and used in a shell that loads ROS and this workspace only. The PC's `~/.bashrc`
loads another workspace, which would otherwise mix with this one.

`pge_shell.sh`, at the root of this repository, opens that shell: it starts from an empty environment,
so nothing loaded by `~/.bashrc` or by the current terminal is kept (other workspaces, a `ROS_DOMAIN_ID`
left from a test), then loads `/opt/ros/jazzy` and the workspace, and shows a `(pge)` prompt. Nothing on
the PC is modified. `bash --norc` is not enough: it skips `~/.bashrc` but keeps what the terminal has
already loaded.

```bash
mkdir -p ~/pge_ws/src && git clone https://github.com/mbedeniel/PGE.git ~/pge_ws/src/PGE
~/pge_ws/src/PGE/pge_shell.sh
```

Then, in the `(pge)` shell:

```bash
vcs import --input src/PGE/pge_real_robots.repos src/
git -C src/motoros2_hw_interfaces apply ../PGE/patches/motoros2_hw_interfaces/0001-declare-realtime-tools-and-trajectory-msgs-dependencies.patch
rosdep check --from-paths src --ignore-src
colcon build --symlink-install --packages-up-to mfja_yaskawa_bringup mfja_yaskawa_pick_place pge_bringup pge_hmi --cmake-args -DBUILD_TESTING=OFF
```

`rosdep check` only reports missing system packages. Those of `mfja_yaskawa_gazebo` and `montrac_gazebo` (Gazebo,
`ros_gz_*`, the digital twin) can be missing: these packages are not built on this PC (`pge_bringup` brings
`montrac_bringup`, not the `montrac` metapackage). MoveIt messages can be reported missing too: on this PC MoveIt
comes from the PC's own workspace, and the Montrac cycle runs in the MoveIt terminal (Yaskawa README, "Montrac cycle
on the right arm"), as does the launch of the whole real cell (`pge_bringup`, orchestrator README).

The conveyor needs `gpio_controllers`, a package of ros2_controllers (`ros2 pkg prefix gpio_controllers` says whether
it is installed). On this PC (10/12/2026) it was not, and the version apt offered (4.43.1) was newer than the installed
ros2_controllers (4.42.1): installing it alone would mix two releases, and updating every ROS package would change
what the PC's other workspace was built against. It is therefore built in this workspace, from the source of the
installed version, before the `colcon build` above; nothing outside the workspace changes:

```bash
ros2 pkg xml joint_trajectory_controller --tag version    # installed version of ros2_controllers: 4.42.1
git clone --depth 1 --branch 4.42.1 https://github.com/ros-controls/ros2_controllers.git /tmp/ros2_controllers
cp -r /tmp/ros2_controllers/gpio_controllers src/
```

Only that package is copied: with the whole repository in `src`, colcon would also rebuild the arm's trajectory
controller. Every other terminal used with the robots starts with:

```bash
~/pge_ws/src/PGE/pge_shell.sh
```

To update after a change on GitHub, in the `(pge)` shell: `git -C src/PGE pull`, then the same `colcon build`
line. The micro-ROS agent keeps running as set up on that PC, in a normal terminal. Use of the real arms: `yaskawa/mfja_yaskawa/README.md`,
section "Real robots on ros2_control".

## Contents

| Path | Content |
|---|---|
| [`yaskawa/`](yaskawa/mfja_yaskawa/README.md) | Yaskawa HC10 / HC10DT: description, controllers, Gazebo simulation with the same ROS 2 interface as the real robots (MotoROS2), Montrac cycle on the right arm |
| [`orchestrator/`](orchestrator/README.md) | Orchestrator of the J1 cycle: state machine calling the right Yaskawa (pick and place action) and the right Montrac (shuttle supervision), safety monitor (FAIL, TIMEOUT, ABORT), services and state topic for the HMI, fake cell for tests without hardware, the whole cycle in Gazebo in the twin's Room 315 (`pge_gazebo`) and on the real cell in one launch (`pge_bringup`) |
| [`hmi/`](hmi/README.md) | HMI of the cell: a web page (START, Stop, Reset, synoptic of the right cell, sequence, counters, journal, offline demo) and the bridge node that serves it and talks to the orchestrator only, never to the arm or the conveyor |
| [`montrac/`](montrac/README.md) | Right Montrac on ros2_control: PLC hardware system, Gazebo hardware system, GPIO controller, device interfaces and the team's shuttle supervision, the same with the real conveyor and in simulation |
| [`patches/mfja_3rd_floor_gz/`](patches/mfja_3rd_floor_gz/README.md) | Local fixes for the twin, kept as patches (Gazebo GUI started after the robots are spawned) |
| [`patches/motoros2_hw_interfaces/`](patches/motoros2_hw_interfaces/README.md) | Local build fix for the MotoROS2 hardware interface |
| [`docs/yaskawa/real_robot_checks.md`](docs/yaskawa/real_robot_checks.md) | Checks to run on the real Yaskawa arms |
| [`docs/yaskawa/real_robot_ros2_control_tests.md`](docs/yaskawa/real_robot_ros2_control_tests.md) | Real Yaskawa arms on ros2_control: robot PC setup, test results, next steps |
| [`pge_shell.sh`](pge_shell.sh) | Opens a shell that loads ROS 2 and the workspace only (used on the PC that drives the robots) |

## Conventions

- Packages are grouped by function under a metapackage (description, bringup, Gazebo simulation).
- Each robot runs in its own namespace; simulation and real robots expose the same ROS 2 interface.
- No hard-coded IP address, local path or personal identifier in code: values live in configuration files or launch arguments.
- External repositories are pinned in `pge.repos`; releases are tagged at each milestone.
