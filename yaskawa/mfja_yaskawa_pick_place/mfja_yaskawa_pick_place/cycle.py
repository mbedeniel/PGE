"""Montrac cycle of the right HC10: the cube goes from the operator to the table, to the Montrac
and back to the table.

The class Cell does the motions; this command-line program runs one full cycle with it, and
pick_place_server (server.py) offers one pick and place per goal of a ROS 2 action, for the
orchestrator.

    ros2 run mfja_yaskawa_pick_place pick_place --table YR1 --montrac MR2 --back YR3
    ros2 run mfja_yaskawa_pick_place pick_place --table YR1 --montrac MR2 --back YR3 \
        --skip-handover
    ros2 run mfja_yaskawa_pick_place pick_place --gripper-only

Phases; the arm goes to the home pose after each one:
  1. preparation: handover pose, the gripper opens, the operator puts the cube between the fingers
     and presses Enter, the gripper closes, the arm puts the cube on table spot --table
     (with --skip-handover the cube is already there);
  2. pick and place one: from --table to the shuttle at Montrac station --montrac;
  3. pick and place two: from --montrac to table spot --back.
In phases 2 and 3 the arm carries the cube through the home pose. The direct motion between a table
spot and a Montrac station passes over the other station, and the fingers touched its block in the
planning model (test with mock hardware, 8/12/2026); through home the gripper and the cube stay at
least 79 mm from the stations and the rail, and 103 mm above the table, for every taught place.
The shuttle is assumed to be stopped at the station: the program does not check it.

The places come from config/montrac_cycle.yaml: the joints of the arm holding the open gripper
around the cube, taught on the real cell. The arm grasps and releases there, and comes from and
leaves vertically, approach_height_m above.

Every motion is planned with MoveIt (move_group started by yaskawa_moveit.launch.py of
mfja_yaskawa_bringup) and executed by arm_controller; the gripper requests go through
gripper_controller. Nothing here depends on the hardware: the same program runs with mock hardware
(yaskawa_mock.launch.py) and on the real arm (yaskawa_real.launch.py).
  - Between poses (home, handover, above a place) the arm makes a direct joint motion, as a point
    to point motion programmed on the pendant: the program refuses a plan that leaves the straight
    line in joint space, so the path is predictable; MoveIt checks it for collisions.
  - Near a place (descend, lift, lower, retract) the TCP follows a vertical straight line with the
    gripper orientation of the place.
Each motion is checked afterwards against the measured joint positions. Ctrl+C cancels the motion
in progress: arm_controller then holds the arm where it is.

Before a run, the operator starts the arm as for any other motion:
    ros2 service call /yaskawa_RIGHT/start_point_queue_mode \
        motoros2_interfaces/srv/StartPointQueueMode {}
    ros2 control switch_controllers -c /yaskawa_RIGHT/controller_manager --activate arm_controller
The program checks that MotoROS2 reports motion possible and that arm_controller and
gripper_controller are active. It never changes the robot's mode itself.

Frames: poses are handled in base_link. move_group works in the model frame of the planning model
(world) and would need TF to convert any other frame, but the arm's TF is published in its
namespace, where move_group does not listen. So the program asks MoveIt once for the pose of
base_link in the model frame (forward kinematics, no TF involved) and converts the poses it
exchanges with the kinematics services itself.
"""

import argparse
import json
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from industrial_msgs.msg import RobotStatus, TriState
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (
    AllowedCollisionEntry, AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
    MotionPlanRequest, MoveItErrorCodes, PlanningScene, PlanningSceneComponents,
    PlanningSceneWorld, PositionIKRequest, RobotState,
)
from moveit_msgs.srv import (
    ApplyPlanningScene, GetCartesianPath, GetMotionPlan, GetPlanningScene, GetPositionFK,
    GetPositionIK,
)
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header

from mfja_yaskawa_pick_place.config import check_sequence, load_config
from mfja_yaskawa_pick_place.geometry import above, joint_detour, tcp_from_tool, to_child, to_parent
from mfja_yaskawa_pick_place.gripper import GripperClient

JOINTS = [f'joint_{i}' for i in range(1, 7)]
CUBE = 'pick_place_cube'
IDENTITY = (0.0, 0.0, 0.0, 1.0)
# A joint motion may leave the straight line in joint space by this much.
DIRECT_TOLERANCE_RAD = 0.01


class Cancelled(Exception):
    """Raised inside a run when Cell.should_stop() becomes true (goal of the action cancelled)."""


def to_pose(position, orientation):
    x, y, z = position
    qx, qy, qz, qw = orientation
    return Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion(x=qx, y=qy, z=qz, w=qw))


class Cell:

    def __init__(self, node, config):
        self.node = node
        self.config = config
        self.namespace = config['namespace']
        self.frame = config['frame']
        self.tool = config['tool_link']
        self.group = config['planning_group']
        self.positions = None
        self.samples = 0
        self.status = None
        self.phase = 0
        self.place = None
        self.places = {}
        self.model_frame = None
        self.base_in_model = None
        # Set by pick_place_server: should_stop() true stops the run at the next wait (the motion
        # in progress is cancelled, as with Ctrl+C); on_stage(stage, place) after each stage.
        self.should_stop = None
        self.on_stage = None
        node.create_subscription(
            JointState, self.path('joint_states'), self._on_joints, qos_profile_sensor_data)
        node.create_subscription(
            RobotStatus, self.path('robot_status'), self._on_status, qos_profile_sensor_data)
        self.gripper = GripperClient(node, self.namespace)
        self.execute_client = ActionClient(node, ExecuteTrajectory, self.path('execute_trajectory'))

    # ------------------------------------------------------------------ ROS plumbing
    def path(self, name):
        return f'/{self.namespace}/{name}'

    def _on_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions and math.isfinite(positions[name]) for name in JOINTS):
            self.positions = [positions[name] for name in JOINTS]
            self.samples += 1

    def _on_status(self, msg):
        self.status = msg

    def check_stop(self):
        if self.should_stop is not None and self.should_stop():
            raise Cancelled('stop requested')

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.check_stop()
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def spin_until(self, predicate, timeout, what):
        end = time.monotonic() + timeout
        while not predicate():
            self.check_stop()
            if time.monotonic() >= end:
                raise TimeoutError(f'{what}: nothing within {timeout:.0f} s.')
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def call(self, name, service_type, request, timeout=20.0):
        client = self.node.create_client(service_type, self.path(name))
        try:
            self.spin_until(client.service_is_ready, timeout, f'service {self.path(name)}')
            future = client.call_async(request)
            self.spin_until(future.done, timeout, f'answer of {self.path(name)}')
            return future.result()
        finally:
            self.node.destroy_client(client)

    def log(self, stage, **values):
        record = {'phase': self.phase, 'stage': stage}
        if self.place:
            record['place'] = self.place
        record['joint_positions_rad'] = self.positions
        print(json.dumps({**record, **values}), flush=True)
        if self.on_stage is not None:
            self.on_stage(stage, self.place or '')

    # ------------------------------------------------------------------ checks
    def motion_possible(self):
        return self.status is not None and self.status.motion_possible.val == TriState.TRUE

    def check_ready(self, motion=True):
        self.spin_until(lambda: self.positions is not None, 10.0,
                        f'joint states on {self.path("joint_states")} (MotoROS2 or its imitation)')
        if not self.gripper.ready(10.0):
            raise RuntimeError('No gripper state: gripper_controller and joint_state_broadcaster '
                               'must be active.')
        if not motion:
            return
        self.spin_until(lambda: self.status is not None, 10.0,
                        f'robot status on {self.path("robot_status")}')
        if not self.motion_possible():
            raise RuntimeError('MotoROS2 reports that motion is not possible: call '
                               'start_point_queue_mode first (it must answer 1) and check the '
                               'teach pendant.')
        controllers = self.call('controller_manager/list_controllers', ListControllers,
                                ListControllers.Request(), timeout=10.0).controller
        states = {controller.name: controller.state for controller in controllers}
        for name in ('arm_controller', 'gripper_controller'):
            if states.get(name) != 'active':
                raise RuntimeError(f'{name} is {states.get(name, "not loaded")}: activate it '
                                   'first.')
        self.spin_until(self.execute_client.server_is_ready, 20.0,
                        f'MoveIt action {self.path("execute_trajectory")} '
                        '(is yaskawa_moveit.launch.py running?)')

    # ------------------------------------------------------------------ frames and places
    def forward_kinematics(self, link, positions):
        """Pose of `link` in the model frame, as (frame name, position, orientation)."""
        response = self.call('compute_fk', GetPositionFK, GetPositionFK.Request(
            fk_link_names=[link],
            robot_state=RobotState(joint_state=JointState(name=JOINTS, position=list(positions)))))
        if response.error_code.val != MoveItErrorCodes.SUCCESS or not response.pose_stamped:
            raise RuntimeError(f'MoveIt forward kinematics of {link} failed, '
                               f'code {response.error_code.val}.')
        stamped = response.pose_stamped[0]
        p, q = stamped.pose.position, stamped.pose.orientation
        return stamped.header.frame_id, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)

    def find_model_frame(self):
        """Read the pose of the base frame in MoveIt's model frame (fixed in the URDF)."""
        name, position, orientation = self.forward_kinematics(self.frame, self.positions)
        if not name:
            raise RuntimeError('MoveIt did not name its model frame.')
        self.model_frame = name
        self.base_in_model = (position, orientation)
        self.log('frames', model_frame=name, base_frame=self.frame,
                 base_in_model_m=list(position), base_in_model_xyzw=list(orientation))

    def in_model(self, pose):
        """Pose (position, orientation) given in the base frame, as a message in the model frame."""
        return to_pose(*to_parent(self.base_in_model, *pose))

    def tool_pose(self, joints):
        """Pose of tool0 in the base frame for the given joint positions."""
        name, position, orientation = self.forward_kinematics(self.tool, joints)
        if name != self.model_frame:
            raise RuntimeError(f'MoveIt answered in frame {name}, not {self.model_frame}.')
        return to_child(self.base_in_model, position, orientation)

    def tcp_of(self, pose):
        return tcp_from_tool(pose[0], pose[1], self.config['tcp_offset_m'])

    def resolve_places(self, names):
        """Grasp pose of tool0 at each place, from its taught joints."""
        untaught = [name for name in ('home', 'handover')
                    if not self.config['poses'][name]['taught']]
        for name in names:
            entry = self.config['places'][name]
            self.places[name] = {**entry, 'grasp': self.tool_pose(entry['joints_rad'])}
            if not entry['taught']:
                untaught.append(name)
            self.log('place', name=name, kind=entry['kind'], taught=entry['taught'],
                     tcp_m=list(self.tcp_of(self.places[name]['grasp'])))
        if untaught:
            print(f'Warning: not taught on the real cell yet (values of the planning model): '
                  f'{", ".join(untaught)}.', file=sys.stderr, flush=True)

    def above(self, name):
        position, orientation = self.places[name]['grasp']
        return above(position, self.config['approach_height_m']), orientation

    # ------------------------------------------------------------------ planning scene
    def apply(self, scene, what):
        response = self.call('apply_planning_scene', ApplyPlanningScene,
                             ApplyPlanningScene.Request(scene=scene))
        if not response.success:
            raise RuntimeError(f'MoveIt refused the planning scene update ({what}).')

    def scene(self, components):
        fields = PlanningSceneComponents
        return self.call('get_planning_scene', GetPlanningScene, GetPlanningScene.Request(
            components=fields(components=components))).scene

    def cube_state(self):
        fields = PlanningSceneComponents
        scene = self.scene(fields.ROBOT_STATE_ATTACHED_OBJECTS | fields.WORLD_OBJECT_NAMES)
        in_hand = any(a.object.id == CUBE for a in scene.robot_state.attached_collision_objects)
        in_world = any(o.id == CUBE for o in scene.world.collision_objects)
        return in_hand, in_world

    def cube_box(self):
        size = self.config['cube_size_m']
        return SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[size, size, size])

    def allow_cube_contacts(self):
        """Let the cube touch the fingers that hold it and the supports it rests on."""
        collision = self.config['collision']
        links = list(collision['gripper_links'])
        for kind_links in collision['support_links'].values():
            links += [link for link in kind_links if link not in links]
        matrix = self.scene(
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX).allowed_collision_matrix
        unknown = [link for link in links if link not in matrix.entry_names]
        if unknown:
            self.node.get_logger().warning(
                f'Links not yet in the allowed collision matrix (check their names): {unknown}')
        for name in [CUBE, *links]:
            if name not in matrix.entry_names:
                matrix.entry_names.append(name)
                for row in matrix.entry_values:
                    row.enabled.append(False)
                matrix.entry_values.append(
                    AllowedCollisionEntry(enabled=[False] * len(matrix.entry_names)))
        cube = matrix.entry_names.index(CUBE)
        for link in links:
            index = matrix.entry_names.index(link)
            matrix.entry_values[cube].enabled[index] = True
            matrix.entry_values[index].enabled[cube] = True
        self.apply(PlanningScene(is_diff=True, allowed_collision_matrix=matrix),
                   'allowed contacts of the cube')

    def cube_at(self, name):
        """Put the cube of the planning scene at a place: centre at the TCP of the grasp pose,
        faces along the fingers."""
        position, orientation = self.places[name]['grasp']
        in_hand, _ = self.cube_state()
        detach = AttachedCollisionObject(
            link_name=self.tool, object=CollisionObject(id=CUBE, operation=CollisionObject.REMOVE))
        cube = CollisionObject(
            id=CUBE, header=Header(frame_id=self.frame), operation=CollisionObject.ADD,
            primitives=[self.cube_box()],
            primitive_poses=[to_pose(self.tcp_of((position, orientation)), orientation)])
        self.apply(PlanningScene(
            is_diff=True,
            robot_state=RobotState(
                is_diff=True, attached_collision_objects=[detach] if in_hand else []),
            world=PlanningSceneWorld(collision_objects=[cube]),
        ), f'cube at {name}')
        if self.cube_state() != (False, True):
            raise RuntimeError(f'MoveIt: the cube is not at {name} in the planning scene.')

    def cube_in_gripper(self):
        # Seen from tool0, the cube sits at the TCP with its faces along the fingers.
        cube = CollisionObject(
            id=CUBE, header=Header(frame_id=self.tool), operation=CollisionObject.ADD,
            primitives=[self.cube_box()],
            primitive_poses=[to_pose((0.0, 0.0, self.config['tcp_offset_m']), IDENTITY)])
        # MoveIt removes the world object of the same id when it attaches this one.
        self.apply(PlanningScene(is_diff=True, robot_state=RobotState(
            is_diff=True, attached_collision_objects=[AttachedCollisionObject(
                link_name=self.tool, object=cube,
                touch_links=self.config['collision']['gripper_links'])],
        )), 'cube in the gripper')
        if self.cube_state() != (True, False):
            raise RuntimeError('MoveIt: the cube is not attached to the gripper.')

    # ------------------------------------------------------------------ motions
    def joint_goal(self, angles, tolerance):
        return Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=angle, tolerance_above=tolerance,
                            tolerance_below=tolerance, weight=1.0)
            for name, angle in zip(JOINTS, angles)])

    def plan(self, stage, goal):
        speed = self.config['speed_scaling']
        response = self.call('plan_kinematic_path', GetMotionPlan, GetMotionPlan.Request(
            motion_plan_request=MotionPlanRequest(
                group_name=self.group, start_state=RobotState(is_diff=True),
                goal_constraints=[goal], allowed_planning_time=8.0, num_planning_attempts=3,
                max_velocity_scaling_factor=speed, max_acceleration_scaling_factor=speed,
            ))).motion_plan_response
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'{stage}: MoveIt planning failed, code {response.error_code.val}; '
                               'the MoveIt terminal says why (for instance a collision found when '
                               'checking the path).')
        return response.trajectory

    def execute(self, stage, trajectory):
        points = len(trajectory.joint_trajectory.points)
        if points == 0:
            raise RuntimeError(f'{stage}: MoveIt returned an empty trajectory.')
        if points == 1:
            # The arm is already at the target (for instance after an interrupted run): nothing to
            # execute. The check that follows each motion still compares the measured position.
            return 0
        if not self.motion_possible():
            raise RuntimeError(f'{stage}: MotoROS2 reports that motion is not possible.')
        future = self.execute_client.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory))
        self.spin_until(future.done, 10.0, f'{stage}: acceptance of the motion by MoveIt')
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError(f'{stage}: MoveIt refused to execute the motion.')
        result = handle.get_result_async()
        try:
            self.spin_until(result.done, 300.0, f'{stage}: end of the motion')
        except BaseException:
            # Ctrl+C, timeout or stop requested: cancel the motion, as move_joint.py does.
            print(f'\n{stage}: cancelling the motion...', file=sys.stderr, flush=True)
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=2.0)
            raise
        response = result.result()
        if (response.status != GoalStatus.STATUS_SUCCEEDED
                or response.result.error_code.val != MoveItErrorCodes.SUCCESS):
            raise RuntimeError(f'{stage}: the motion failed (status {response.status}, '
                               f'MoveIt code {response.result.error_code.val}).')
        return points

    def wait_new_state(self, stage):
        self.spin_for(0.2)
        sample = self.samples
        self.spin_until(lambda: self.samples > sample, 5.0,
                        f'{stage}: joint states after the motion')

    def joint_motion(self, stage, joints):
        """Direct joint motion to `joints`; return the number of trajectory points executed."""
        trajectory = self.plan(stage, self.joint_goal(joints, 0.0003))
        detour = joint_detour([p.positions for p in trajectory.joint_trajectory.points])
        if detour > DIRECT_TOLERANCE_RAD:
            raise RuntimeError(f'{stage}: MoveIt planned a detour ({detour:.3f} rad from the '
                               'direct joint motion), probably around an obstacle; nothing was '
                               'executed. Teach a pose that gives a free direct path.')
        return self.execute(stage, trajectory)

    def check_tcp(self, stage, target, points):
        self.wait_new_state(stage)
        actual = self.tcp_of(self.tool_pose(self.positions))
        wanted = self.tcp_of(target)
        error = math.dist(actual, wanted)
        self.log(stage, target_tcp_m=list(wanted), tcp_m=list(actual), tcp_error_m=error,
                 trajectory_points=points)
        if error > self.config['tcp_tolerance_m']:
            raise RuntimeError(f'{stage}: the TCP is {1000 * error:.1f} mm from its target '
                               '(did the arm follow?).')

    def go_pose(self, name):
        """Direct joint motion to the home or handover pose."""
        self.place = None
        target = self.config['poses'][name]['joints_rad']
        points = self.joint_motion(name, target)
        self.wait_new_state(name)
        error = max(abs(actual - goal) for actual, goal in zip(self.positions, target))
        self.log(name, joint_error_rad=error, trajectory_points=points)
        if error > self.config['joint_tolerance_rad']:
            raise RuntimeError(f'{name}: joint error {error:.4f} rad (did the arm follow?).')

    def go_above(self, stage, name):
        """Direct joint motion above a place; the taught joints seed the inverse kinematics."""
        self.place = name
        target = self.above(name)
        ik = self.call('compute_ik', GetPositionIK, GetPositionIK.Request(
            ik_request=PositionIKRequest(
                group_name=self.group, ik_link_name=self.tool, avoid_collisions=True,
                timeout=Duration(sec=1),
                pose_stamped=PoseStamped(header=Header(frame_id=self.model_frame),
                                         pose=self.in_model(target)),
                robot_state=RobotState(is_diff=True, joint_state=JointState(
                    name=JOINTS, position=list(self.places[name]['joints_rad']))),
            )))
        if ik.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'{stage} {name}: no inverse kinematics solution '
                               f'(MoveIt code {ik.error_code.val}).')
        solution = dict(zip(ik.solution.joint_state.name, ik.solution.joint_state.position))
        points = self.joint_motion(stage, [solution[n] for n in JOINTS])
        self.check_tcp(stage, target, points)

    def line(self, stage, target):
        """Straight line of the TCP to `target` (pose of tool0 in the base frame)."""
        speed = self.config['speed_scaling']
        result = self.call('compute_cartesian_path', GetCartesianPath, GetCartesianPath.Request(
            header=Header(frame_id=self.model_frame), start_state=RobotState(is_diff=True),
            group_name=self.group, link_name=self.tool, waypoints=[self.in_model(target)],
            max_step=0.005, revolute_jump_threshold=0.15, avoid_collisions=True,
            max_velocity_scaling_factor=speed, max_acceleration_scaling_factor=speed,
        ))
        if result.error_code.val != MoveItErrorCodes.SUCCESS or result.fraction < 0.9999:
            raise RuntimeError(
                f'{stage}: straight motion possible on {100 * result.fraction:.1f} % of the way '
                f'only (MoveIt code {result.error_code.val}).')
        self.check_tcp(stage, target, self.execute(stage, result.solution))

    def gripper_request(self, request, stage):
        settings = self.config['gripper']
        self.gripper.pulse(request, settings['hold_s'], settings['timeout_s'])
        self.spin_for(settings['settle_s'])
        self.log(stage, gripper_request=request)

    # ------------------------------------------------------------------ phases
    def pick(self, name):
        self.cube_at(name)
        self.go_above('approach', name)
        self.line('descend', self.places[name]['grasp'])
        self.gripper_request('close', 'grasp')
        self.cube_in_gripper()
        self.line('lift', self.above(name))

    def put(self, name):
        position, orientation = self.places[name]['grasp']
        self.go_above('approach', name)
        self.line('lower', (above(position, self.config['release_clearance_m']), orientation))
        self.gripper_request('open', 'release')
        self.cube_at(name)
        self.line('retract', self.above(name))

    def preparation(self, table, skip_handover):
        self.phase = 1
        self.go_pose('home')
        if skip_handover:
            self.cube_at(table)
            self.log('cube_already_placed', place=table)
            return
        self.go_pose('handover')
        self.gripper_request('open', 'handover_open')
        try:
            input('Put the cube between the fingers, then press Enter: ')
        except EOFError:
            raise RuntimeError('handover: no operator input (run the program in a terminal).')
        self.gripper_request('close', 'handover_close')
        self.cube_in_gripper()
        self.put(table)
        self.go_pose('home')

    def pick_and_place(self, phase, source, destination):
        self.phase = phase
        self.place = None
        self.log('start', source=source, destination=destination)
        self.pick(source)
        self.go_pose('home')
        self.put(destination)
        self.go_pose('home')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--table', help='table spot where the cube is put in the preparation')
    parser.add_argument('--montrac', help='Montrac station of pick and place one')
    parser.add_argument('--back', help='table spot of pick and place two')
    parser.add_argument('--skip-handover', action='store_true',
                        help='the cube is already on --table: no handover')
    parser.add_argument('--gripper-only', action='store_true',
                        help='only the gripper requests: start request, close, open')
    parser.add_argument('--config', help='configuration file (default: config/montrac_cycle.yaml '
                                         'of this package)')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    try:
        config = load_config(args.config)
        if not args.gripper_only:
            if not (args.table and args.montrac and args.back):
                parser.error('give --table, --montrac and --back (or --gripper-only)')
            check_sequence(config, args.table, args.montrac, args.back)
    except (OSError, ValueError) as error:
        parser.error(f'configuration: {error}')

    rclpy.init()
    node = rclpy.create_node('pick_place')
    cell = Cell(node, config)
    try:
        cell.check_ready(motion=not args.gripper_only)
        cell.gripper_request(config['gripper']['start_request'], 'gripper_start')
        if args.gripper_only:
            cell.gripper_request('close', 'closed')
            cell.gripper_request('open', 'opened')
            return 0
        cell.find_model_frame()
        cell.resolve_places(dict.fromkeys([args.table, args.montrac, args.back]))
        cell.allow_cube_contacts()
        cell.preparation(args.table, args.skip_handover)
        cell.pick_and_place(2, args.table, args.montrac)
        cell.pick_and_place(3, args.montrac, args.back)
        print(f'Done: the cube is on table spot {args.back}; the arm is at home.', flush=True)
        return 0
    except KeyboardInterrupt:
        print('\nInterrupted: the motion in progress was cancelled; arm_controller holds the arm.',
              file=sys.stderr)
        return 130
    except (RuntimeError, TimeoutError, ValueError) as error:
        print(f'Stopped: {error}', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
