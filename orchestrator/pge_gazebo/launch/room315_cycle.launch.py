"""The whole J1 cycle in Gazebo, in the digital twin's Room 315: right Montrac, right HC10, MoveIt,
pick and place server, orchestrator, and a cube that the gripper carries.

    ros2 launch pge_gazebo room315_cycle.launch.py
    ros2 service call /orchestrator/start pge_orchestrator_interfaces/srv/StartCycle \
        "{shuttle: 0, source: YR1, station: MR1, destination: YR3}"      (another terminal)

Started in this order:
  1. the twin's room (mfja_3rd_floor_bringup room_315_only.launch.py) without its own robots, with
     its shuttle node off (ros2_control moves the shuttles) and without its window;
  2. once the world answers: the right Montrac (montrac_gazebo, start_gazebo:=false, one shuttle),
     the right HC10 (mfja_yaskawa_gazebo, robots:=right; its TF is left to MoveIt), the bridges of
     the shuttle poses, MoveIt with the planning model of the arm in the twin on simulated time
     (yaskawa_moveit.launch.py twin:=true use_sim_time:=true), the pick and place server with the
     places of the twin (mfja_yaskawa_pick_place/config/montrac_cycle_twin.yaml), the cube node,
     the orchestrator, and start_arm.py of mfja_yaskawa_bringup (start_point_queue_mode, then
     arm_controller active, as the operator does);
  3. once the arm can move and the cube is in the world: the Gazebo window (gui:=true), looking at
     the right cell. It comes last so that it draws every model (a model spawned while the window
     starts is not drawn).
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.actions import SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WORLD = 'room_315_only'
ARM = 'yaskawa_RIGHT'
SHUTTLE_MODELS = [f'room315_right_shuttle_{i}' for i in range(1, 5)]
# Gazebo window: camera position and the point it looks at (the right cell, the HC10 and P1/P2).
VIEW_EYE = (-13.6, -1.2, 2.6)
VIEW_TARGET = (-15.2, -3.6, 0.8)


def _as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _launch(package, name, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), 'launch', name)),
        launch_arguments=arguments.items())


def _wait(name, condition, timeout_s):
    """Process that ends once `condition` (a shell test) holds, or after timeout_s."""
    return ExecuteProcess(
        cmd=['bash', '-c', f'for i in $(seq {timeout_s}); do {condition} && exit 0; sleep 1; '
                           f'done; echo "{name}: not ready after {timeout_s} s"; exit 1'],
        name=name, output='screen')


def _move_view():
    dx, dy, dz = (VIEW_TARGET[i] - VIEW_EYE[i] for i in range(3))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    w = math.cos(yaw / 2) * math.cos(pitch / 2)
    x = -math.sin(yaw / 2) * math.sin(pitch / 2)
    y = math.cos(yaw / 2) * math.sin(pitch / 2)
    z = math.sin(yaw / 2) * math.cos(pitch / 2)
    request = (f'pose: {{position: {{x: {VIEW_EYE[0]}, y: {VIEW_EYE[1]}, z: {VIEW_EYE[2]}}}, '
               f'orientation: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}, w: {w:.4f}}}}}')
    return ExecuteProcess(
        cmd=['bash', '-c',
             'sleep 5; for i in $(seq 60); do '
             'gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera '
             f'--reptype gz.msgs.Boolean --timeout 1000 --req "{request}" '
             '2>/dev/null | grep -q "data: true" && exit 0; sleep 1; done'],
        name='room315_view', output='log')


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    partition = arg('gz_partition')
    gui = _as_bool(arg('gui'))
    pick_share = get_package_share_directory('mfja_yaskawa_pick_place')
    places = arg('places_file') or os.path.join(pick_share, 'config', 'montrac_cycle_twin.yaml')
    gui_config = os.path.join(get_package_share_directory('mfja_robot_control_config'),
                              'config', 'room315_runtime_safe.gui.config')

    world_up = _wait('wait_world', f'gz service -l 2>/dev/null | grep -q "^/world/{WORLD}/create$"',
                     180)
    start_arm = Node(package='mfja_yaskawa_bringup', executable='start_arm.py', name='start_arm',
                     arguments=['--robot', 'right'], output='screen')
    in_world = ' && '.join(f'gz model --list 2>/dev/null | grep -q "{m}"'
                           for m in (ARM, 'montrac_right', arg('cube_name')))
    all_spawned = _wait('wait_models', in_world, 300)

    after_world = [
        _launch('montrac_gazebo', 'montrac_gazebo.launch.py', {
            'start_gazebo': 'false', 'world_name': WORLD, 'gz_partition': partition,
            'shuttles': arg('shuttles')}),
        _launch('mfja_yaskawa_gazebo', 'yaskawa_gazebo.launch.py', {
            'start_gazebo': 'false', 'world_name': WORLD, 'poses': 'room_315',
            'robots': 'right', 'publish_robot_tf': 'false', 'gz_partition': partition}),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='shuttle_pose_bridge',
             output='screen',
             arguments=[f'/model/{m}/pose@geometry_msgs/msg/TransformStamped[gz.msgs.Pose'
                        for m in SHUTTLE_MODELS]),
        _launch('mfja_yaskawa_bringup', 'yaskawa_moveit.launch.py', {
            'robot': 'right', 'twin': 'true', 'use_sim_time': 'true', 'rviz': arg('rviz')}),
        Node(package='mfja_yaskawa_pick_place', executable='pick_place_server',
             arguments=['--config', places], ros_arguments=['-p', 'use_sim_time:=true'],
             output='screen'),
        Node(package='pge_gazebo', executable='cube_node', name='pge_cube', output='screen',
             parameters=[{'use_sim_time': True, 'world': WORLD, 'places_file': places,
                          'model_name': arg('cube_name'), 'start_place': arg('cube_start'),
                          'shuttle_models': SHUTTLE_MODELS}],
             remappings=[('/tf', f'/{ARM}/tf'), ('/tf_static', f'/{ARM}/tf_static')]),
        _launch('pge_orchestrator', 'orchestrator.launch.py', {}),
        start_arm,
        RegisterEventHandler(OnProcessExit(target_action=start_arm, on_exit=[all_spawned])),
    ]
    window = [LogInfo(msg=f'Room 315 up: arm, Montrac and cube ({arg("cube_start")}) in the '
                          'world. START the cycle with /orchestrator/start.')]
    if gui:
        window += [
            _launch('ros_gz_sim', 'gz_sim.launch.py', {
                'gz_args': f'-g --gui-config {gui_config}', 'on_exit_shutdown': 'true'}),
            _move_view(),
        ]
    return [
        SetEnvironmentVariable('GZ_PARTITION', partition),
        _launch('mfja_3rd_floor_bringup', 'room_315_only.launch.py', {
            'robots': 'none', 'enable_room315_kinematic_shuttles': 'false', 'gui': 'false',
            'gz_partition': partition}),
        world_up,
        RegisterEventHandler(OnProcessExit(target_action=world_up, on_exit=after_world)),
        RegisterEventHandler(OnProcessExit(target_action=all_spawned, on_exit=window)),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Gazebo window, opened once everything is in the world.'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz window of MoveIt.'),
        DeclareLaunchArgument('gz_partition', default_value='pge',
                              description='Gazebo partition of this simulation.'),
        DeclareLaunchArgument('shuttles', default_value='1',
                              description='Shuttles on the right Montrac (the orchestrator expects '
                                          'expected_shuttles, 1 by default).'),
        DeclareLaunchArgument('places_file', default_value='',
                              description='Places of the arm (default: montrac_cycle_twin.yaml).'),
        DeclareLaunchArgument('cube_start', default_value='YR1',
                              description='Place where the cube starts.'),
        DeclareLaunchArgument('cube_name', default_value='pge_cube'),
        OpaqueFunction(function=_setup),
    ])
