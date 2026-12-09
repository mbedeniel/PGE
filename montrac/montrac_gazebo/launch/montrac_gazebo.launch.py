"""Simulate the right Montrac in Gazebo Harmonic with gz_ros2_control.

* start_gazebo:=true (default): empty world (1 ms step) + /clock bridge, with the rails and the
  shuttle models of the digital twin (config/standalone_scene.yaml). The conveyor is where it is in
  the twin's world, about 15 m from the origin: the camera of the Gazebo window is moved onto the
  rails once the window is up (config/standalone_scene.yaml, view).
* start_gazebo:=false: spawn the conveyor into the twin's world, already running and started with
  its own shuttle node off (enable_room315_kinematic_shuttles:=false), so that only ros2_control
  moves the shuttles. Both launches must use the same gz_partition.

Then, in the namespace of the conveyor (/conveyor), as with the real PLC (montrac_bringup):
  1. robot_state_publisher with the description, gz_sim:=true
  2. ros_gz_sim create: the conveyor model, whose gz_ros2_control plugin runs the controller_manager
     with montrac_gz_hardware/MontracGazeboSystem (rail, devices and shuttles: rail_file)
  3. gpio_controller (same controllers file as the real conveyor), once the model is in the world
  4. conveyor_node: device topics and services, shuttle supervision
"""

import math
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _spawn_model(world, name, sdf_file, pose):
    x, y, z, roll, pitch, yaw = (str(v) for v in pose)
    return Node(
        package='ros_gz_sim',
        executable='create',
        name=f'spawn_{name}',
        output='screen',
        arguments=['-world', world, '-name', name, '-file', sdf_file,
                   '-x', x, '-y', y, '-z', z, '-R', roll, '-P', pitch, '-Y', yaw],
    )


def _move_view(view):
    """Moves the camera of the Gazebo window to view['eye'], looking at view['target'].

    Uses the /gui/move_to/pose service of the window, retried until the window answers. The
    window is given a few seconds first: a request made before it has built its scene is lost.
    """
    eye, target = view['eye'], view['target']
    dx, dy, dz = (target[i] - eye[i] for i in range(3))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))   # positive: looking down
    # Quaternion of roll 0, pitch, yaw (camera looks along its x axis).
    w = math.cos(yaw / 2) * math.cos(pitch / 2)
    x = -math.sin(yaw / 2) * math.sin(pitch / 2)
    y = math.cos(yaw / 2) * math.sin(pitch / 2)
    z = math.sin(yaw / 2) * math.cos(pitch / 2)
    request = (f'pose: {{position: {{x: {eye[0]}, y: {eye[1]}, z: {eye[2]}}}, '
               f'orientation: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}, w: {w:.4f}}}}}')
    return ExecuteProcess(
        cmd=['bash', '-c',
             'sleep 5; for i in $(seq 60); do '
             'gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera '
             f'--reptype gz.msgs.Boolean --timeout 1000 --req "{request}" '
             '2>/dev/null | grep -q "data: true" && exit 0; sleep 1; done'],
        name='montrac_view',
        output='log',
    )


def _launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    start_gazebo = _as_bool(arg('start_gazebo'))
    world = arg('world_name') or ('empty' if start_gazebo else 'room_315_only')
    namespace = arg('namespace').strip('/')
    rail_file = arg('rail_file') or os.path.join(
        get_package_share_directory('montrac_description'), 'config', 'montrac_right_rail.yaml')
    controllers = os.path.join(
        get_package_share_directory('montrac_bringup'), 'config', 'montrac_controllers.yaml')
    twin_models = os.path.join(get_package_share_directory('mfja_3rd_floor_description'), 'models')

    actions = []
    if arg('gz_partition'):
        actions.append(SetEnvironmentVariable('GZ_PARTITION', arg('gz_partition')))

    if start_gazebo:
        resource_path = twin_models + (
            os.pathsep + os.environ['GZ_SIM_RESOURCE_PATH']
            if os.environ.get('GZ_SIM_RESOURCE_PATH') else '')
        gz_args = '-r empty.sdf' if _as_bool(arg('gui')) else '-r -s empty.sdf'
        actions += [
            SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
                launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
            ),
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='montrac_clock_bridge',
                arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
                output='screen',
            ),
        ]
        scene_file = os.path.join(
            get_package_share_directory('montrac_gazebo'), 'config', 'standalone_scene.yaml')
        with open(scene_file, 'r', encoding='utf-8') as stream:
            scene = yaml.safe_load(stream)
        with open(rail_file, 'r', encoding='utf-8') as stream:
            shuttles = [s['model'] for s in yaml.safe_load(stream)['shuttles']]
        if arg('shuttles'):
            shuttles = shuttles[:int(arg('shuttles'))]
        for item in scene['scenery']:
            actions.append(_spawn_model(
                world, item['name'], os.path.join(twin_models, item['model'], 'model.sdf'),
                item['pose']))
        if _as_bool(arg('gui')):
            actions.append(_move_view(scene['view']))
        for shuttle in shuttles:
            model = scene['shuttle_models'].get(shuttle)
            if model is None:
                raise RuntimeError(f'No model for shuttle {shuttle} in {scene_file}')
            actions.append(_spawn_model(
                world, shuttle, os.path.join(twin_models, model, 'model.sdf'),
                [0, 0, -10, 0, 0, 0]))

    robot_description = xacro.process_file(
        os.path.join(get_package_share_directory('montrac_description'),
                     'urdf', 'montrac_right.urdf.xacro'),
        mappings={
            'gz_sim': 'true',
            'robot_namespace': namespace,
            'controller_params_file': controllers,
            'rail_file': rail_file,
            'shuttle_count': arg('shuttles'),
        },
    ).toxml()

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_montrac_right',
        output='screen',
        arguments=['-world', world, '-name', 'montrac_right', '-string', robot_description],
    )
    spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=namespace,
        output='screen',
        arguments=['gpio_controller', '--controller-manager', f'/{namespace}/controller_manager',
                   '--controller-manager-timeout', '120'],
    )
    actions += [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            output='screen',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        ),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[spawner])),
        Node(
            package='montrac_conveyor',
            executable='conveyor_node',
            namespace=namespace,
            output='screen',
            parameters=[{'supervision': _as_bool(arg('supervision')), 'use_sim_time': True}],
        ),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_gazebo', default_value='true',
                              description='true: empty world with the rails and shuttles. '
                                          'false: spawn into a running twin world.'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Show the Gazebo window (start_gazebo:=true).'),
        DeclareLaunchArgument('world_name', default_value='',
                              description='Default: empty, or room_315_only with start_gazebo:=false.'),
        DeclareLaunchArgument('gz_partition', default_value='',
                              description='Gazebo partition; must match the running world.'),
        DeclareLaunchArgument('namespace', default_value='conveyor',
                              description='Namespace of the conveyor, as on the real one.'),
        DeclareLaunchArgument('rail_file', default_value='',
                              description='Default: montrac_description/config/montrac_right_rail.yaml'),
        DeclareLaunchArgument('shuttles', default_value='',
                              description='Number of shuttles simulated (the first ones of the rail '
                                          'file). Default: all, as many as on the real conveyor.'),
        DeclareLaunchArgument('supervision', default_value='true',
                              description='true: the shuttle supervision drives the conveyor; '
                                          'false: it only tracks the shuttles.'),
        OpaqueFunction(function=_launch_setup),
    ])
