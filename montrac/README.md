# Montrac on ros2_control

The right Montrac of Room 315 (Stäubli side: posts P1 and P2 in front of the HC10 arm, P3 and P4 in front of the
Stäubli) is driven through ros2_control. The controllers and the nodes above them are the same with the real PLC,
with mock hardware and in Gazebo. Only the hardware system changes, chosen by a xacro argument.

This follows the plan agreed with the client on 13/11/2026 (poly-rosintro, chapter 22, MOTKIN example):

| Step of the plan | Here |
|---|---|
| 1. Simple program without ROS, giving access to the conveyor | The team's `automate_plc.py` (team Montrac repository). Here, `montrac_hardware` adds a Modbus link without ROS (`PlcLink`) and the probe `montrac_plc_probe`. |
| 2. ros2_control `SystemInterface` plugin, modelled on motkin-ros2-hardware-interface | `montrac_hardware/MontracPlcSystem` |
| 3. `montrac_description` whose xacro argument `gz_sim` loads the hardware plugin or the Gazebo plugin, replacing the kinematic backend | `montrac_description` + `montrac_gz_hardware/MontracGazeboSystem` |

## Architecture

```text
 orchestrator, scripts, team tools
     │  shuttle level: envoyer_navette, cmd/appel_navette, cmd/liberer_navette, navettes, troncons
     │  device level:  ps1 … cpi8, a1/right … a12/left, a1/set_direction …, st1/set_release …
 conveyor_node (montrac_conveyor) ── team supervision montrac_logique.py, unchanged
     │  gpio_controller/commands, gpio_controller/gpio_states
 gpio_controller (gpio_controllers/GpioCommandController)            same file in every mode
     │  ros2_control GPIOs (montrac_description/ros2_control/montrac_io.xacro)
     ├── MontracPlcSystem           real conveyor: PLC through Modbus TCP
     ├── mock_components/GenericSystem   interfaces only (commands copied to the states)
     └── MontracGazeboSystem        simulated conveyor, shuttle models moved in Gazebo
```

Everything runs in the namespace of the conveyor, `/conveyor`, the one of the team document "Interfaces ROS 2 du
convoyeur à navettes".

## Packages

| Package | Content |
|---|---|
| `montrac` | Metapackage; this README |
| `montrac_interfaces` | `EnvoyerNavette.srv` of the team supervision, unchanged |
| `montrac_description` | GPIOs of the conveyor with their PLC registers; xacro switch real / mock / Gazebo; rail, devices and shuttles of the simulation (`config/montrac_right_rail.yaml`) |
| `montrac_hardware` | `MontracPlcSystem` (real conveyor), Modbus link without ROS, `montrac_plc_probe` |
| `montrac_gz_hardware` | `MontracGazeboSystem` (Gazebo), conveyor simulation without ROS (`RailSimulation`) |
| `montrac_bringup` | Controllers file (all modes) and launch of the real or mock conveyor |
| `montrac_gazebo` | Launch of the simulated conveyor, alone or in the twin's world |
| `montrac_conveyor` | `conveyor_node`: device topics and services, team shuttle supervision |

## Choices

**One GPIO per device, named as on the PLC.** The conveyor has no joint: what the PLC offers is stops, indexers,
switch requests and binary sensors. Each is a ros2_control GPIO named as in the PLC program and the platform document
"Automatismes: convoyeurs à navettes" (ST1, PI1, A1, PS1, CP1, CPI1). The PLC register of each interface is a
parameter of the description (`register`, `right_register`, `left_register`), so the driver holds no address and the
description says completely how the conveyor is wired (poly §20.2.1). Interfaces:

| Device | Command | States |
|---|---|---|
| stop ST1 … ST24 | `release` (1 let pass, 0 stop) | `release` (read back) |
| indexer PI1, PI2, PI7, PI8 | `engage` (1 engaged) | `engage` (read back) |
| switch A1, A2, A11, A12 | `direction` (1 right, 0 left, seen from the shuttle) | `right`, `left` (DiD, DiG) |
| sensor PS*, CP*, CPI* | — | `detected` |
| `plc` | — | `connected` (1 while the PLC answers) |

A switch has a single `direction` command, so the two request bits of the PLC can never be set together (rule of the
team document).

**A standard controller.** `gpio_controllers/GpioCommandController` carries every GPIO: commands on
`/conveyor/gpio_controller/commands`, states on `/conveyor/gpio_controller/gpio_states`. Routing the shuttles is not the
control law of a device but an application on top (the "conveying sequencer" of the 13/11 meeting): the team
supervision runs there, in `conveyor_node`, on the states and commands of the controller. The controller keeps only
the last command message it received, so a single object (`GpioPlc`) publishes the commands, always the whole table.

**The real hardware system holds no logic** (poly §22.3). It writes a stop or indexer register when the command
differs from the value read back. A switch request is a pulse: it writes 1 in the PLC request register of the
requested side when the `direction` command changes. While the position feedback does not confirm it, it writes it
again every `request_repeat_ms`; the PLC program clears the request register itself. The team code did the same,
every 80 ms. Nothing is written before a controller gives a command.

`read()` and `write()` never block: a thread of `PlcLink` reads all registers with one request every 100 ms and sends
the writes (poly §22.1.4). `on_activate` fails if the PLC does not answer. `on_deactivate` closes every stop (safe
state: shuttles wait at the next stop). A lost link sets `plc/connected` to 0 and is retried every second.

The Modbus client is written here (functions 3 and 6 only, tested against a fake PLC) rather than taken from a library
such as libmodbus, so that nothing has to be installed on the PC that drives the robots.

**The simulation is the conveyor as the PLC sees it.** `RailSimulation` (no ROS, no Gazebo, unit-tested) receives the
same commands and returns the same states:

- shuttles have no identity and move at constant speed, keeping their distance;
- a closed stop holds a shuttle, and so does an engaged indexer at its post;
- a switch takes `switch_time_s` to turn, with both feedbacks at 0 meanwhile;
- a switch that turns under a shuttle derails it, and so does a converging switch reached from the wrong branch.
  Derailments are logged as warnings.

The Gazebo system moves the twin's shuttle models with a pose command each cycle. It replaces the twin's kinematic
shuttle node and its `set_pose` service calls. The Gazebo description adds one joint that nothing uses: the Jazzy
gz_ros2_control plugin starts its controller_manager only for a model with at least one joint that is not fixed
(comment in `gazebo/montrac_gazebo.urdf.xacro`).

**The shuttles run at their speed in Gazebo (`montrac_gz_hardware` 0.2.0).** gz_ros2_control calls `write()` at every
Gazebo step (1 ms), each time with the time since the last controller update, and `read()` and the controllers every 20
ms (50 Hz, the rate at the time). Version 0.1.0 advanced the conveyor in `write()` by that time: 1 + 2 + ... + 20 ms for
20 ms of simulated time, so the shuttles ran 10.5 times too fast (2.1 m/s instead of 0.2), a switch turned in 0.1 s and
a sensor stayed on about 50 ms. The conveyor now advances in `read()`, once per update, by the controller period;
`write()` gives the commands and moves the shuttle models (the world can only be changed before the physics step). Seen
on 10/12/2026: a shuttle reached MR1 1.7 s after the call. In a Gazebo run of the orchestrator's cycle without window
(fake arm), the shuttle's loop from MR1 back to MR1 took 3.5 s with 0.1.0 and 35 s with 0.2.0.

What comes from the twin and what is new:

| From the twin (unchanged) | New here, and why |
|---|---|
| Rail geometry (14 segment files) and calibration | `RailSimulation`: a ros2_control hardware system is a C++ plugin, and the twin's simulation is a Python node outside ros2_control. The routing rules (switch selects the branch, converging switch guards its branch, wrong state makes the shuttle fall) are the twin's, ported. |
| Rail, frame and shuttle models (meshes), shuttle names | The devices of the real PLC (10 stops, 4 indexers, 18 sensors, switch feedback) in place of the twin's DZI/DA sensors and 4 stoppers |
| Places of the twin's stoppers and slots | Shuttles without identity or individual commands, as on the real conveyor |
| The room 315 world (`start_gazebo:=false` spawns the conveyor into it) | |

The rail geometry is the twin's (files copied unchanged, origin in `config/twin_segments/README.md`). The twin numbers
its switches in travel order. The real names are A11, A12, A1, A2 (twin A1 to A4). That puts P1/P2 in front of the
HC10 and the short side of the central loop between A12 and A1. The team supervision assumes that short side: ST1
always open, shuttles held at ST23/ST24 until A1 is set.

Stops and posts are at the twin's stoppers and slots. The CP sensors sit 0.33 m after their switch, where a shuttle has
left it, because the supervision turns a switch back as soon as CP sees the shuttle. These places, the speed and the
switch time are assumptions to measure (see the end).

**The team code is kept as it is.** `montrac_logique.py` is copied from the team repository with one line changed (the
import of the Modbus class): it runs on `GpioPlc`, which has the methods of their `AutomateConvoyeur`. `conveyor_node`
offers the API of their `montrac_ros_node.py` under the same names; their Tk HMI is not used. Additions:

- the device services of the team document (`aX/set_direction`, `stX/set_release`), plus `piX/set_engage`. They are
  refused while the supervision drives the conveyor, rather than being overwritten 80 ms later. `set_supervision false`
  hands the devices over; the shuttles are still tracked;
- `envoyer_navette` also accepts the stations of the orchestrator: MR1 = post P1 (section `T1_P1`), MR2 = post P2
  (`T2_P2`). On the real cell P2 is the post closer to the HC10, the first one after A11; P1 comes next;
- `envoyer_navette` without a timeout (0) waits `call_timeout_s`, 120 s (the team's node: 30 s). A call can take two
  loops of the central loop, one more when the shuttle has just passed the switch, about 25 s each on the real
  conveyor;
- for a post, `envoyer_navette` waits until the shuttle is at the post (its PS sensor), not only in the section. The
  supervision reports T2_P2 as soon as CP9 sees the shuttle, about 0.6 m before P2;
- `reset_tracking` (`std_srvs/srv/Trigger`) forgets the tracked shuttles; each one is found again at the next sensor
  it reaches (all stops are closed while none is tracked, so it stops there). For a shuttle counted twice, or after
  shuttles were moved by hand;
- a switch does not turn while a shuttle may be on it (below): a request for it, from the supervision or by hand, is
  applied once it is clear (`switch_clear_s`, 4 s), and the node logs it;
- each change of the supervision's view of a shuttle is logged: section, sensor, target and decision, for instance
  `NAV_1 in T0_DROITE (PS20), target T2_P2: STOP ST20 : ATTENTE A11->D` (`log_decisions`, `shuttle_log.py`). On the
  real conveyor the reason of a failed call was only found by recording the `navettes` topic by hand; the log now
  tells it. Countdowns in a decision do not make new lines, so a run of several minutes gives a few dozen.

**No sensor change is lost.** The supervision follows a shuttle from section to section by the sensors it passes
(each stays on about 0.5 s at 0.2 m/s) and reads them every 80 ms. On 10/12/2026, in Gazebo with MoveIt and RViz on a
laptop, one shuttle was counted twice (NAV_1 and NAV_2) after 11 minutes of circulation, and the orchestrator's cycle
then failed: the phantom held a section the real shuttle needed. A shuttle passed a sensor between two reads, and at
the next sensor, two sections further, the supervision took it for a new shuttle. In that run the shuttles were ten
times too fast (sensors on for about 50 ms, see above); at the real speed, a pause of the computer of 1 to 3 s does
the same. Reproduced offline (the team supervision on the rail simulation, with pauses, and with the Gazebo timing of
0.1.0), then fixed without touching the team code:

- `GpioPlc` records every change of the sensors and hands them to the supervision one per read, oldest first: after a
  pause the supervision replays what it missed, in order (`gpio_plc.py`);
- `conveyor_node` subscribes to the GPIO states with a queue of 10 s of messages (`states_queue_depth`: 200 at 20 Hz,
  500 when the rate was 50 Hz; with the default of 10 messages, a pause of the whole node still lost the changes). If
  the supervision ever falls further behind, the oldest changes are dropped and the node logs an error.

Offline, with 30 to 40 pauses of 1 to 3 s in 12 minutes, the tracking failed in 6 runs out of 6 before the fix and
stayed right in 6 out of 6 after it; with the queue of 10 instead of 500, it still failed in 5 out of 6. With the
Gazebo timing of 0.1.0, a second shuttle appeared in 3 runs out of 3 before the fix and in none after it.

**No switch turns under a shuttle (`montrac_conveyor` 0.3.0).** The supervision turns a switch for the shuttle it
believes waits at the stop before it, and opens the stop once the switch is in position. A free shuttle circulates
with the stops open; after PS20 it is on A11 within a second, but the supervision counts it in T0_DROITE until
PS23 sees it. A call to MR1 in that moment turns A11 under it. On 10/12/2026 the orchestrator's START came at that
moment and the shuttle derailed at A11 in Gazebo (`envoyer_navette` then timed out). Offline, at the real speed, a
call to MR1 at each moment of one loop of a free shuttle (145 calls, every 0.25 s) derailed it 11 times. `GpioPlc`
(ours, not the team code) now holds the position of a switch for `switch_clear_s` after the last moment a shuttle
could pass one of its stops open: sensor of the stop on while the stop is open, for each stop just before a switch
(`devices.SWITCH_APPROACHES`: ST20 for A11, ST1 for A1, ST23 and ST24 for A12, ST4 and ST5 for A2). The request is
applied once the switch is clear. The supervision, which waits for the position feedback before it opens the stop,
finds the shuttle at PS23 and sends it round once more (about 35 s). With the twin's geometry a shuttle at 0.2 m/s
is clear 3.2 s after that moment; 4 s still covers 0.16 m/s. A shuttle waiting at a closed stop does not hold the
switch. After the fix: no derailment in the 145 calls (all reached MR1, in 34 s at most); in Gazebo, a START sent
0.6 s after the shuttle passed PS20 derailed it at A11 before the fix and gave a full cycle after it. With two or
three shuttles the results are the same as before (offline). The supervision's own 2.5 s hold of A12 and A2 stays.
This also protects the real conveyor, whatever the PLC program does.

**No address in the repository.** `plc_host` has no default and is given at launch; the address is on the platform
wiki.

**Controller manager at 20 Hz (`montrac_bringup` 0.2.0).** Every update publishes the states of the 37 GPIOs, and
`conveyor_node`, in Python, handles each message. At 50 Hz, on the robot PC (a virtual machine without real-time
scheduling), the node used 93 % of a core on 10/12/2026: 84 % in the thread of the ROS executor, about 1 % in each
callback; the supervision logic alone costs about 1 % (measured without ROS). The PLC is read every 100 ms, so 50 Hz
only repeated the same values; at 20 Hz each reading is still seen at least once, and Gazebo advances the conveyor by
1 cm per update at 0.2 m/s. The same file serves every mode.

## Running

Workspace with this repository and the digital twin (`pge.repos`), sourced. Build:

```bash
colcon build --symlink-install --packages-up-to montrac
```

System dependencies: `rosdep install --from-paths src --ignore-src -y` from the workspace root (the whole `src`,
so that rosdep finds the twin's `mfja_3rd_floor_description`, which only exists as source). On the PC that drives the
robots, without Gazebo: `--packages-up-to montrac_bringup`, after checking that `gpio_controllers` is installed
(`ros2 pkg prefix gpio_controllers`); if it is not, see "Workspace on the PC that drives the robots" in the root
README.

Mock hardware (interfaces, controllers and nodes without the PLC):

```bash
ros2 launch montrac_bringup montrac.launch.py
```

Real conveyor:

```bash
ros2 launch montrac_bringup montrac.launch.py hardware:=real plc_host:=<PLC address> faulty_sensors:=PS22,CPI8
```

`faulty_sensors:=PS22,CPI8` only while the sensors of post P1 do not work ("First tests on the real conveyor" below).

The launch of the whole real cell (`pge_bringup`, [orchestrator README](../orchestrator/README.md)) starts it the same
way, with the right HC10, MoveIt and the orchestrator.

Gazebo, conveyor alone (rails, three shuttles waiting at ST20, ST23 and ST4: red, blue, green; the view moves onto
the rails once the window is up):

```bash
ros2 launch montrac_gazebo montrac_gazebo.launch.py
```

If the view does not move, right-click `room315_cell_path_right_1` in the entity tree of the Gazebo window and
choose "Move to".

`shuttles:=2` (or 1) simulates only the first shuttles of the rail file. Until the supervision handles three shuttles
(see below), use it for demonstrations: with two shuttles, one is sent to MR1 and the other to MR2.

Gazebo, in the twin's world: the twin first, with its own shuttle node off, then the conveyor. Both must use the
same Gazebo partition (the twin's default changes at every launch):

```bash
ros2 launch mfja_3rd_floor_bringup room_315_only.launch.py gz_partition:=pge enable_room315_kinematic_shuttles:=false
ros2 launch montrac_gazebo montrac_gazebo.launch.py start_gazebo:=false gz_partition:=pge
```

Checks, the same in every mode:

```bash
ros2 control list_hardware_interfaces -c /conveyor/controller_manager
ros2 topic echo /conveyor/navettes
ros2 service call /conveyor/envoyer_navette montrac_interfaces/srv/EnvoyerNavette "{nav_id: '', cible: 'MR1', timeout_s: 60.0}"
ros2 service call /conveyor/set_supervision std_srvs/srv/SetBool "{data: false}"
ros2 service call /conveyor/st20/set_release std_srvs/srv/SetBool "{data: true}"
```

## First tests on the real conveyor

In this order (poly §22.8.2), with the person in charge of the cell and one shuttle on the conveyor:

1. Read only, without ROS: `ros2 run montrac_hardware montrac_plc_probe <PLC address> read 110 64` (stops 110 to
   119, PS 120 to 129, CPI 130 to 133, CP 140 to 143, indexers 150 to 153, switch feedback right 160 to 163 and left
   170 to 173). Move a shuttle by hand and watch its sensor change.
2. Mock hardware, then the real conveyor with `supervision:=false`: states only, no command.
   `ros2 topic echo --once /conveyor/navettes std_msgs/msg/String` lists the shuttles found on a sensor.
3. One stop with no shuttle near it (`st2/set_release`), then one switch with the track clear (`a1/set_direction`).
   The probe reads the register back.
4. The supervision with one shuttle: `envoyer_navette` to MR2, then MR1, then `cmd/liberer_navette`. Then more
   shuttles.

Results on 10/12/2026 (robot PC, `montrac_conveyor` 0.3.0, one shuttle):

| Check | Result |
|---|---|
| Probe, read only | One shuttle on PS23 (at ST23), the four switches left |
| Link and safe state | Connected at activation; on Ctrl+C, "Safe state: 10 stops closed" |
| Tracking only | The shuttle found on PS23 |
| ST2 by hand | %MW111 at 1, then 0 |
| A1 by hand | Right, then left, confirmed by the position feedback |
| Supervision, free shuttle | Circulates on the central loop, about 25 s per loop |
| MR2 (post P2, the one closer to the HC10) | Reached; at the post PS21 and CPI7 are on. The call came just as the shuttle passed ST20 open: A11 was held left (switch hold, logged), the shuttle did one more loop and was then sent right, without derailing |
| MR1 (post P1, the next one) | The shuttle reaches the post, but **PS22 and CPI8 stay at 0 with it standing there**: the supervision still places it at P2 and the call times out |

**Known problem of the real conveyor: the two sensors of post P1 (PS22, CPI8) do not see the shuttle** (the team
reported it to the platform manager). Without anything more:

- a shuttle left at P1 is invisible: at start-up the supervision finds no shuttle ("Aucune navette detectee") and
  nothing moves. Move it by hand onto the central loop;
- a shuttle that leaves P2 goes through P1, unseen, and the supervision counts it again at PS24 as a new shuttle,
  with a ghost left at P2. The ghost then holds A12 for itself ("ATTENTE A12 (NAV_1)") and reserves T0_GAUCHE: the
  real shuttle waits at ST20 or ST23 ("RESERVE T0_GAUCHE") and never comes back (orchestrator, 10/12/2026: the
  cycle stopped in CIRCULATING with TRANSPORT_FAILED). Call
  `ros2 service call /conveyor/reset_tracking std_srvs/srv/Trigger` once the shuttle stands still.

Until they are repaired, launch with `faulty_sensors:=PS22,CPI8` (below): a shuttle leaving P2 is then followed
through P1, and the cycle runs with MR2. MR1 still cannot be used: a shuttle stopped at P1 is not seen. Remove the
argument once the sensors work again.

**Faulty sensors replaced by the layout (`montrac_conveyor` 0.5.0).** A section whose sensors are all faulty is
passed unseen, and the supervision follows a shuttle only to the next section. On this conveyor T6_OUEST (PS24) can
only be reached through T1_P1, and T1_P1 only from T2_P2. So with `faulty_sensors:=PS22,CPI8` (launch argument of
`montrac.launch.py` and of `real_cell.launch.py`, parameter of `conveyor_node`), when a shuttle has entered T2_P2
and PS24 then rises, the sensor changes handed to the supervision get, just before that rise, a pulse of PS22: the
supervision moves the shuttle into T1_P1, then into T6_OUEST, as if P1's sensors had worked; the team supervision is
unchanged. The rule is found from the supervision's tables (`faulty_sensors.py`), not written for P1. Nothing is added
at start-up, without a shuttle entering P2 (a sensor of PS24 going off and on again), or when a sensor listed as
faulty is seen working (the node then says so). The device topics (`/conveyor/ps22`, ...) keep the real values, and
each pulse added is logged (`PS22 added before PS24: ...`). Offline, with the team supervision: without the setting
the shuttle leaving P2 is counted twice, with it the shuttle is followed into T6_OUEST (`test_faulty_sensors.py`).

On the real conveyor, 10/12/2026 (`montrac_conveyor` 0.5.0, `faulty_sensors:=PS22,CPI8`, one shuttle, the
orchestrator's J1 cycle with MR2): the start-up warning was printed and NAV_1 found on PS4 0.6 s after start; called
to MR2 from T0_BAS, it waited 0.6 s at ST20 for A11, then reached CPI7 8.7 s after the call. Released after the
loading, it was followed through P1 ("PS22 added before PS24", 4.0 s after the release), then T6_OUEST, T0_GAUCHE,
T0_BAS, T0_DROITE and back to CPI7 27.2 s after the release: counted once, no ghost, and the cycle went on to the
unloading.

## Tests

`colcon test --packages-select montrac_hardware montrac_gz_hardware montrac_conveyor`:

- `montrac_hardware`: Modbus client and link against a fake PLC on the loopback (reads, writes, PLC exception, lost
  and restored link, grouping of the registers into one request);
- `montrac_gz_hardware`: conveyor simulation on a test loop (stops, gap between shuttles, switches, derailments,
  interlock, indexers, sensors), and the rail file as installed (shuttles waiting at the stops, a shuttle sent to P2
  in front of the HC10, a shuttle at ST1 still on A12);
- `montrac_conveyor`: `GpioPlc` (names of the supervision, freshness of the states, whole command table, sensor
  changes handed over in order, oldest dropped beyond the limit, a switch held while a shuttle passes its stop open
  and turned once clear, not held by a shuttle waiting at a closed stop), one cycle of the team supervision on it,
  and the two cases seen in Gazebo: a pause while the shuttle passes a sensor no longer creates a second shuttle; a
  shuttle called just after it passed ST20 open is not derailed at A11.

## What the simulation shows about the supervision

The team supervision was run unchanged on the simulated conveyor, with three calls in a row (P1, P2, then P3) and 1
to 3 shuttles:

- **one shuttle:** it reaches P1, then P2. The third trip, to P3, derailed it at A1. The shuttle is called while
  it crosses the short side A12–A1: ST1 stays open, so it reaches A1 while A1 is still turning. Tracking also lags: a
  shuttle that has passed PS20 and A11 is still counted in T0_DROITE until PS23 sees it;
- **sending one shuttle to MR1, then another to MR2** (the orchestrator's case): works with one or two shuttles; with
  three, MR2 times out (offline at the real speed, with and without the switch hold). The Gazebo runs with three
  shuttles (MR2 timed out, or a shuttle derailed at A11) were made with `montrac_gz_hardware` 0.1.0, shuttles ten
  times too fast: to run again;
- **two or three shuttles, longer runs:** the tracking loses shuttles. A stop opened for one shuttle lets the one following it pass
  too. Because ST1 is always open, a shuttle can enter a post section that is already occupied (rule 3 checks A1, not
  the section after it). The supervision then waits or turns a switch under the wrong shuttle.

These come from the supervision rules, not from ros2_control: on the real conveyor they depend on the real distances
and switch time. (The shuttle counted twice after a pause of the computer and the switch turned under a shuttle that
passed its stop open are different cases, handled in `montrac_conveyor`, see above; a switch that starts turning
while a shuttle comes to it with the stop open, as at A1 with ST1 always open, is not.) To look at with the team
before tests with several shuttles. `switch_interlock: true` in the rail file makes a simulated switch wait until it
is clear, if the PLC program turns out to protect its switches.

## To measure on the real conveyor

Then update `montrac_description/config/montrac_right_rail.yaml`:

- shuttle speed, and the distance between two queued shuttles;
- time for a switch to turn;
- whether the PLC program refuses to turn a switch under a shuttle (`switch_interlock`);
- the places of the stops, posts and sensors, above all CP1 and CP9 after A1 and A11;
- whether the HC10 reaches P1 from the taught joints of MR1 (`mfja_yaskawa_pick_place`), once the sensors of P1 work;
  P2 from MR2 was reached in the cycle of 10/12/2026.

Measured so far (10/12/2026, one shuttle): a free shuttle loops the central loop in about 25 s; from T0_BAS to P2, 8.7
s with a 0.6 s wait at ST20; from P2 round the central loop back to P2, 27.2 s.

## Credits

The PLC program, the register map and the shuttle supervision (`montrac_logique.py`, `EnvoyerNavette.srv`) are the
work of the PGE team members in charge of the Montrac PLC, repository `5A-SRI-PGE-USINE4-0-2026/montrac` (MIT). The
rail geometry and calibration come from the digital twin `aip-primeca-occitanie/mfja_3rd_floor_gz` (Apache-2.0).
