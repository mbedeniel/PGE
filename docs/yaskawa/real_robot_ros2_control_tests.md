# Tests: real Yaskawa arms on ros2_control (motoros2_hw_interfaces)

Goal: drive the real arms with the same `joint_trajectory_controller` as in simulation, through the hardware
interface [`motoros2_hw_interfaces`](https://github.com/b-robotized/motoros2_hw_interfaces), which uses the
MotoROS2 "point queue" mode (nothing to install on the controllers). Choice agreed with the platform manager
and the client on 20/11/2026; it also lifts the 200-point limit per trajectory.

Full procedure: `yaskawa/mfja_yaskawa/README.md`, section "Real robots on ros2_control".

## Setup on the PC that drives the robots (MFJA, room 315)

- The PC must keep the fixed address that MotoROS2 on both controllers uses for the micro-ROS agent
  (addresses on the platform wiki). Its room-network connection must use manual addressing only.
- Separate workspace `~/pge_ws`, built from `pge_real_robots.repos`; the existing workspace of the PC is not
  modified. The tests of 24–25/11 were run in `bash --norc` shells, which skip `~/.bashrc` but keep what the
  terminal had already loaded: the PC's workspace was therefore still loaded, under ours. Since then the
  workspace is built and used in `pge_shell.sh`, which starts from an empty environment (root README).
- micro-ROS agent: the one already set up on the PC, unchanged.

Network issue fixed on 24/11/2026: the room-network connection of the PC also requested an address by DHCP.
With no DHCP server on that network, the activation failed every 45 s and the fixed address disappeared, so
the robots lost the agent intermittently. The connection now uses manual addressing.

## Results of 24/11/2026, right arm (HC10, `yaskawa_RIGHT`)

| Step | Result |
|---|---|
| a. `move_joint.py` on the simulated arm (`ROS_DOMAIN_ID=42`) | Passed |
| b. Real launch, `arm_controller` inactive | Hardware interface active (asynchronous, 50 Hz), positions read identical to MotoROS2's, services `start_point_queue_mode` and `queue_traj_point` present |
| c. `start_point_queue_mode` | READY (1), servos on |
| d. `arm_controller` activated | The arm does not move; command/measurement error ≈ 1e-5 rad |
| e. First motion (joint 6, 0.1 rad and back) | Passed on 25/11/2026 (see below) |

Points sent to MotoROS2 in 61 s of holding: 3050, of which 87 failed (2.85 %). All failures are replies that
arrived after the 30 ms timeout; MotoROS2 refused no point. Mean round trip of one call: 16.9 ms. 50 Hz is
therefore suitable; 100 Hz would fail most of the time.

Left arm (HC10DT): controller not reachable that day.

## Results of 25/11/2026, right arm

| Test | Result |
|---|---|
| Joint 6, 0.1 rad and back (`move_joint.py`, 100 points, peak 0.031 rad/s) | Passed, three times |
| Joints 1 to 5, 0.1 rad and back each | Passed |
| 600-point trajectory (joint 6, `--points 300 --back`) | Passed: the 200-point limit no longer applies |
| Joint 6, 0.3 rad in 10 s, and a 0.26 rad return at 0.082 rad/s | Passed |
| Cancel during motion (Ctrl+C) | Passed: the arm stops where it is, no jump back |
| Recovery sequence (deactivate, `reset_error`, `start_point_queue_mode`, activate) | Works; to repeat after a real emergency stop |
| `stop_traj_mode` while the launch still runs | Refused ("increment queue not empty"): stop the launch first |

Final positions read right after each result are within 0.0007 rad of the target; the arm settles on the
target shortly after. Points sent after about 4 min 40 s: 14104, of which 561 failed (3.98 %): 560 late
replies and 1 point refused by MotoROS2 (cause to read in the launch output).

Gripper, through `write_single_io` directly: open (10134) and close (10135) act on the change 0 → 1;
putting the output back to 0 does nothing; the robot controller never resets the outputs.

Gripper through ros2_control (`GPIOSystem` + `gripper_controller`, `gripper.py --robot right close`, then
`open`): passed. The outputs read 0 before the command, the pulse is sent and the gripper closes, then opens.
The first attempt failed only because the terminals still had `ROS_DOMAIN_ID=42` from the mock test.

## Same controllers in simulation, 25/11/2026 (development laptop)

After the alignment described in the Yaskawa README ("Same controllers in simulation and on the real arms"):

| Check | Mock | Gazebo |
|---|---|---|
| `joint_state_broadcaster` and `arm_controller` active | Yes | Yes (`arm_controller` commands: position) |
| `<ns>/joint_states`: one publisher (MotoROS2 imitation, as on the real arms) | Yes | Yes |
| `move_joint.py --robot right --joint 6 --delta 0.1 --back` | Passed | Passed |
| `gripper.py --robot right close` | Passed | Not simulated yet |
| `execute_trajectory.py` of `mfja_ros2_yaskawa`, real-robot mode, both arms | – | Passed (lead-in and main trajectory) |

This configuration then ran on the real right arm: Montrac cycle (8/12/2026) and J1 cycle (10/12/2026), below.

## Same start-up in simulation, 25/11/2026 (development laptop, Gazebo)

After the alignment described in the Yaskawa README ("Same start-up"), right arm unless stated:

| Check | Result |
|---|---|
| `arm_controller` at launch | Inactive; both arms held still |
| `move_joint.py` before any motion mode | Refused (controller not running) |
| `start_point_queue_mode` | READY (1) |
| `start_traj_mode` while point-queue mode is active | Refused, code 114 ("Another trajectory mode is already active") |
| Activation of `arm_controller`, then `move_joint.py` (joint 6, 0.1 rad and back) | Passed |
| `stop_traj_mode` with `arm_controller` active | Refused ("increment queue not empty"), as on the real arm |
| `stop_traj_mode` after deactivating `arm_controller` | Accepted |
| `execute_trajectory.py` of `mfja_ros2_yaskawa` (trajectory mode), both arms | Passed; `arm_controller` inactive again afterwards |

## Same interfaces in Gazebo, 26/11/2026 (development laptop)

With the Gazebo hardware system `mfja_yaskawa_gz_hardware` (Yaskawa README, "Why our own Gazebo hardware
system") and a single controllers file for every mode, right arm unless stated:

| Check | Result |
|---|---|
| Controllers at launch | `joint_state_broadcaster` and `gripper_controller` active, `arm_controller` inactive |
| Interfaces after `start_point_queue_mode` and activation | `joint_6/position`, `joint_6/velocity` and `gripper/init`, `open`, `close` claimed, as on the real arm |
| `move_joint.py` (joint 6, 0.3 rad and back in 10 s, peak 0.094 rad/s) | Passed, back at 0.0000 rad |
| `gripper.py close` | Passed (states 0 before, pulse sent and read back) |
| `stop_traj_mode` after deactivating `arm_controller` | Accepted |
| `execute_trajectory.py` of `mfja_ros2_yaskawa` (trajectory mode), both arms | Passed |
| Arms while `arm_controller` is inactive | Held still |

## MoveIt and mode rules in simulation, 26/11/2026 (development laptop)

Mock (`publish_robot_tf:=false` with MoveIt) and Gazebo, right arm unless stated:

| Check | Result |
|---|---|
| MoveIt (`yaskawa_moveit.launch.py`) on the mock, point-queue mode, scaling 0.10: Plan, then Execute | Passed: executed through `arm_controller`, status SUCCEEDED |
| `execute_trajectory.py` of `mfja_ros2_yaskawa` (trajectory mode), both arms, Gazebo | Passed (lead-in and main trajectory on each arm) |
| `arm_controller` during `execute_trajectory.py` | Active only between the script's `start_traj_mode` and `stop_traj_mode` |
| `move_joint.py`, joint 1 (0.3 and 0.1 rad) and joint 6 (0.1 and 0.2 rad), mock and Gazebo | Passed, back at 0.0000 rad |
| `move_joint.py`, left arm, joint 1, 0.5 rad in 2 s, 2.5 s, 3 s | Refused before sending at 2 s and 2.5 s (peak 0.393 and 0.314 rad/s); passed at 3 s (0.262 rad/s) |
| `move_joint.py` after deactivating `arm_controller` | Goal rejected |
| `move_joint.py` on the left arm, point-queue mode started on the right arm only | Goal rejected: the start-up is per arm |
| `start_traj_mode` while point-queue mode is active | Refused: 114, "Another trajectory mode is already active" |
| `start_point_queue_mode` again in point-queue mode | 1 READY, nothing changed |

## Montrac cycle, 8/12/2026 (development laptop, then right arm)

`mfja_yaskawa_pick_place` 0.2.0, places taught on the real cell (home, handover, T1 to T3, M1, M2; renamed YR1 to YR3,
MR1, MR2 in 0.3.0 with the same values; since 0.5.0, 10/12/2026, M1 is MR2 and M2 is MR1, the post numbers of the
conveyor):

| Check | Result |
|---|---|
| Mock: cube carried straight from table spot T1 to Montrac station M1 | Refused by MoveIt's path check: finger `mors_link1` touches the block of station M2 (`ergots2_link`) on the way. The cube is now carried through home |
| Mock: `--table T1 --montrac M1 --back T3 --skip-handover`, then `--table T2 --montrac M2 --back T1` with the handover | Passed: places within 0.4 mm, vertical lines within 0.002 mm, home and handover within 0.0003 rad |
| Real: `--gripper-only`, then `gripper.py close` and `open` | Requests read back at 1, but the fingers did not move: to investigate on the controller side (robot group selected on the teach pendant, job `gestion_pince`) |
| Real: cycle at speed scaling 0.10 | Handover and table spot T1 reached; the motion from above T1 to home stopped twice by the safety unit: pendant "SPEED LIMIT (FUNCTIONAL SAFETY)", drives off, `arm_controller` aborted (status 6, MoveIt code -4). Planned gripper speed on that motion 160-180 mm/s, against 110-135 mm/s on the motion from home to the handover, which passed |
| Real: `--table T1 --montrac M1 --back T3 --skip-handover` at speed scaling 0.05, no cube | Passed: every motion of the three phases, places within 0.25 mm, vertical lines within 0.02 mm, home within 0.0003 rad |
| Real: planning on the robot PC | Every plan answered (the 20 s timeout of 7/12/2026 did not come back with a single `move_group` running) |

## J1 cycle on the real cell, 10/12/2026 (robot PC, `real_cell.launch.py`)

The whole cell in one launch (orchestrator README, "The real cell, in one launch"): MotoROS2 waited for, the arm read
where MotoROS2 puts it, `start_point_queue_mode`, `arm_controller` active, then the pick and place server driven by the
orchestrator, places of `montrac_cycle.yaml` at speed scaling 0.05, station MR2.

| Check | Result |
|---|---|
| First START | Refused (NOT_READY): the controller was in alarm (PULSE LIMIT); cleared by moving the arm back into range with the teach pendant |
| LOADING, first run | Every motion done in 99 s; the gripper did not close |
| Whole cycle, with `faulty_sensors:=PS22,CPI8` on the Montrac | Ran to the end: LOADING about 88 s, UNLOADING, DONE |
| Warnings during the run | "Trigger read/write called while the previous async trigger is still in progress" for the arm and the gripper hardware every cycle, overruns of 36 to 74 ms at 50 Hz, two "Failed to call service '/yaskawa_RIGHT/queue_traj_point'. Skipping." 5 s apart, "Failed to read single IO '10133'" every ~0.2 s; the cycle still ran to the end |
| Ctrl+C at the end | `start_arm.py`: "stop_traj_mode not accepted (no answer)", the services were already gone: call `stop_traj_mode` by hand and check the teach pendant |

## Next

1. Gripper on the real arm: make the fingers act again (robot group selected after teaching, job `gestion_pince`,
   IO read failures of 10133/10134, effect of the "init" output OT#100).
2. Real right arm: a real emergency stop followed by the recovery sequence, an emergency stop during motion, a
   series of J1 cycles (endurance).
3. Ask the platform manager for the speed limit of the safety unit (value and monitored points) to set the speed
   with a known margin.
4. Watch the call failure rate and the overruns during motion; read the cause of the point refused by MotoROS2.
5. The same tests on the left arm.
6. Simulation: the gripper fingers in Gazebo (the gripper interfaces are already those of the real arm).
