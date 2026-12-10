"""Right Montrac outside Gazebo: real conveyor (PLC) or mock hardware.

    ros2 launch montrac_bringup montrac.launch.py                             # mock hardware
    ros2 launch montrac_bringup montrac.launch.py hardware:=real plc_host:=<PLC address>

Starts, in the namespace of the conveyor (/conveyor):
  1. robot_state_publisher with the description (montrac_description, montrac_right.urdf.xacro)
  2. ros2_control_node: MontracPlcSystem (real) or mock_components/GenericSystem (mock)
  3. gpio_controller (gpio_controllers/GpioCommandController), from config/montrac_controllers.yaml,
     the same file as in Gazebo
  4. conveyor_node (montrac_conveyor): device topics and services, shuttle supervision

The address of the PLC is on the platform wiki; it is given here and never stored in the
repository. The real conveyor is chosen only with hardware:=real.

faulty_sensors:=PS22,CPI8 lists sensors known not to work (on the real conveyor on 10/12/2026,
the sensors of post P1): the supervision then follows a shuttle through their section by the
layout of the conveyor (montrac_conveyor, faulty_sensors.py). Empty by default.
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HARDWARE = ('mock', 'real')


def _as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    hardware = arg('hardware')
    if hardware not in HARDWARE:
        raise RuntimeError(f'hardware must be one of {HARDWARE}, got "{hardware}"')
    if hardware == 'real' and not arg('plc_host'):
        raise RuntimeError('hardware:=real needs plc_host:=<address of the PLC> (platform wiki).')
    namespace = arg('namespace').strip('/')

    robot_description = xacro.process_file(
        os.path.join(get_package_share_directory('montrac_description'),
                     'urdf', 'montrac_right.urdf.xacro'),
        mappings={
            'use_mock_hardware': str(hardware == 'mock').lower(),
            'use_real_hardware': str(hardware == 'real').lower(),
            'plc_host': arg('plc_host'),
            'plc_port': arg('plc_port'),
        },
    ).toxml()
    controllers = os.path.join(
        get_package_share_directory('montrac_bringup'), 'config', 'montrac_controllers.yaml')

    faulty = arg('faulty_sensors')
    return [
        LogInfo(msg=f'Montrac ({hardware}) in namespace /{namespace}, supervision '
                    + ('driving' if _as_bool(arg('supervision')) else 'tracking only')
                    + (f', faulty sensors {faulty}' if faulty else '')),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=namespace,
            output='screen',
            parameters=[controllers, {'use_sim_time': False}],
            remappings=[('~/robot_description', 'robot_description')],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            output='screen',
            arguments=['gpio_controller', '--controller-manager', f'/{namespace}/controller_manager'],
        ),
        Node(
            package='montrac_conveyor',
            executable='conveyor_node',
            namespace=namespace,
            output='screen',
            parameters=[{'supervision': _as_bool(arg('supervision')),
                         'faulty_sensors': faulty}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='mock',
                              description='mock (no PLC) or real (the PLC of the conveyor).'),
        DeclareLaunchArgument('plc_host', default_value='',
                              description='Address of the PLC (hardware:=real; platform wiki).'),
        DeclareLaunchArgument('plc_port', default_value='502',
                              description='Modbus TCP port of the PLC.'),
        DeclareLaunchArgument('namespace', default_value='conveyor',
                              description='Namespace of the conveyor (team document: /conveyor).'),
        DeclareLaunchArgument('supervision', default_value='true',
                              description='true: the shuttle supervision drives the conveyor; '
                                          'false: it only tracks the shuttles.'),
        DeclareLaunchArgument('faulty_sensors', default_value='',
                              description='Sensors known not to work, for instance PS22,CPI8 '
                                          '(montrac_conveyor, faulty_sensors.py). Empty: none.'),
        OpaqueFunction(function=_launch_setup),
    ])
