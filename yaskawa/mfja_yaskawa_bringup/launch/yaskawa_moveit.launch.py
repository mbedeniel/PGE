"""MoveIt and RViz on our arm_controller, for one Yaskawa arm.

Plan in RViz, then execute through /<ns>/arm_controller/follow_joint_trajectory: the
joint_trajectory_controller started by yaskawa_real.launch.py (real arm) or yaskawa_mock.launch.py.

The planning model (URDF, SRDF, kinematics, joint limits, RViz configuration) is the one of
motoman_hc10_moveit_config (repository mfja_ros2_yaskawa), reused without change; only the execution
differs: config/moveit_controllers.yaml of this package instead of MotoROS2's own action.

Requirements: MoveIt and motoman_hc10_moveit_config. On the PC that drives the robots they are in the
PC's own workspace, so run this file by its path from a normal terminal, while the controllers run in
the pge_shell.sh terminal:

    ros2 launch ~/pge_ws/src/PGE/yaskawa/mfja_yaskawa_bringup/launch/yaskawa_moveit.launch.py robot:=right

Before executing: start_point_queue_mode, then activate arm_controller (Yaskawa README).

With the arm in Gazebo (mfja_yaskawa_gazebo): use_sim_time:=true (the controllers and the joint
states run on the simulated clock), and twin:=true when the arm is in the digital twin's Room 315:
the planning model is then config/moveit_twin/yaskawa_RIGHT_twin.urdf.xacro, the same arm with the
twin's table, rail and cell frame around it (the twin does not place them as the real cell has
them). rviz:=false runs without the window.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

# This file is used by its path as well as installed: find the controllers file next to it.
CONFIG_DIR = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config')
CONTROLLERS_FILE = os.path.join(CONFIG_DIR, 'moveit_controllers.yaml')
TWIN_MODELS = {'RIGHT': os.path.join(CONFIG_DIR, 'moveit_twin', 'yaskawa_RIGHT_twin.urdf.xacro')}


def _as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _launch_setup(context):
    side = LaunchConfiguration('robot').perform(context).upper()
    sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
    twin = _as_bool(LaunchConfiguration('twin').perform(context))
    rviz = _as_bool(LaunchConfiguration('rviz').perform(context))
    ns = f'yaskawa_{side}'
    moveit_share = get_package_share_directory('motoman_hc10_moveit_config')
    config = os.path.join(moveit_share, 'config')
    if twin and side not in TWIN_MODELS:
        raise RuntimeError(f'twin:=true: no twin planning model for the {side.lower()} arm.')
    model_file = (os.path.normpath(TWIN_MODELS[side]) if twin
                  else os.path.join(config, f'{ns}.urdf.xacro'))

    moveit_config = (
        MoveItConfigsBuilder(ns, package_name='motoman_hc10_moveit_config')
        .robot_description(file_path=model_file)
        .robot_description_semantic(file_path=os.path.join(config, f'{ns}.srdf'))
        .robot_description_kinematics(file_path=os.path.join(config, 'kinematics.yaml'))
        .joint_limits(file_path=os.path.join(config, 'joint_limits.yaml'))
        .trajectory_execution(file_path=os.path.normpath(CONTROLLERS_FILE))
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .to_moveit_configs()
    )
    moveit_params = moveit_config.to_dict()
    moveit_params['move_group_namespace'] = f'/{ns}'

    tf_remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    actions = [
        LogInfo(msg=f'MoveIt on /{ns}/arm_controller/follow_joint_trajectory'
                    f'{", planning model of the twin" if twin else ""}'
                    f'{", simulated time" if sim_time else ""}'),
        # TF of the planning model. Its robot_description topic is renamed: the controller manager of
        # the arm already reads <ns>/robot_description.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=ns,
            output='screen',
            parameters=[moveit_config.robot_description, {'use_sim_time': sim_time}],
            remappings=tf_remappings + [('robot_description', 'moveit/robot_description')],
        ),
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            namespace=ns,
            output='screen',
            parameters=[moveit_params, {'use_sim_time': sim_time}],
        ),
    ]
    if rviz:
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            namespace=ns,
            output='screen',
            arguments=['-d', os.path.join(config, f'moveit_{side}.rviz')],
            parameters=[
                moveit_params,
                {'use_sim_time': sim_time},
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                moveit_config.joint_limits,
            ],
            remappings=tf_remappings,
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='right', choices=['left', 'right'],
                              description='Arm: right (HC10, yaskawa_RIGHT) or left (HC10DT, yaskawa_LEFT).'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true with the arm in Gazebo (simulated clock).'),
        DeclareLaunchArgument('twin', default_value='false',
                              description='true: planning model of the arm in the twin\'s Room 315 '
                                          '(right arm only).'),
        DeclareLaunchArgument('rviz', default_value='true', description='false: no RViz window.'),
        OpaqueFunction(function=_launch_setup),
    ])
