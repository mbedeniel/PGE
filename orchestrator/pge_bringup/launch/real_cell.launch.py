# Copyright 2026 Niel MBEDE
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""The J1 cycle on the real cell in one launch: right HC10, right Montrac, MoveIt, pick and place
server, orchestrator.

    ros2 launch pge_bringup real_cell.launch.py plc_host:=<PLC address>
    ros2 service call /orchestrator/start pge_orchestrator_interfaces/srv/StartCycle \
        "{shuttle: 0, source: YR1, station: MR1, destination: YR3}"      (another terminal)

The address of the Montrac PLC is on the platform wiki: it is given here, never stored in the
repository. The micro-ROS agent is not started here: it runs on the PC as set up there, and
MotoROS2 on the robot controller connects to it.

Started in this order:
  1. the right Montrac (montrac_bringup, hardware:=real): its PLC at plc_host, the team
     supervision driving the shuttles;
  2. wait_motoros2.py: waits until MotoROS2 of /yaskawa_RIGHT answers (its joint states arrive);
  3. then the right HC10 on ros2_control (yaskawa_real.launch.py, arm_controller inactive), MoveIt
     with the planning model of the real cell (yaskawa_moveit.launch.py), the pick and place
     server with the taught places (montrac_cycle.yaml of mfja_yaskawa_pick_place, speed scaling
     0.05), the orchestrator, and start_arm.py --stay (positions checked, start_point_queue_mode,
     arm_controller active: the arm holds its position). start_arm:=false leaves the last step to
     the operator (Yaskawa README, steps 3 and 4).
Ctrl+C stops everything: the orchestrator cancels a pick and place in progress, the Montrac
hardware closes every stop, and start_arm.py ends point-queue mode (stop_traj_mode) once
ros2_control has stopped.

rehearsal:=true: the same start-up without any hardware: the arm on mock hardware with the
MotoROS2 imitation, the Montrac in Gazebo with one shuttle (montrac_gazebo). On a computer
connected to the robots, only with another ROS_DOMAIN_ID (the mock arm has the real arm's names).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARM = 'yaskawa_RIGHT'
START = ('ros2 service call /orchestrator/start pge_orchestrator_interfaces/srv/StartCycle '
         '"{shuttle: 0, source: YR1, station: MR1, destination: YR3}"')


def _as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _launch(package, name, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), 'launch', name)),
        launch_arguments=arguments.items())


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    rehearsal = _as_bool(arg('rehearsal'))
    plc_host = arg('plc_host')
    if not rehearsal and not plc_host:
        raise RuntimeError('real_cell.launch.py needs plc_host:=<address of the Montrac PLC> '
                           '(platform wiki), or rehearsal:=true to run without hardware.')
    places = arg('places_file')
    actions = []

    if rehearsal:
        actions.append(LogInfo(
            msg='Rehearsal without hardware: right HC10 on mock hardware (MotoROS2 imitation), '
                'right Montrac in Gazebo with one shuttle, MoveIt, pick and place server, '
                'orchestrator.'))
        conveyor = _launch('montrac_gazebo', 'montrac_gazebo.launch.py',
                           {'shuttles': '1', 'gui': arg('gui')})
        arm = _launch('mfja_yaskawa_bringup', 'yaskawa_mock.launch.py',
                      {'robot_model': 'hc10', 'publish_robot_tf': 'false'})
    else:
        actions.append(LogInfo(
            msg=f'Real cell: right Montrac (PLC {plc_host}:{arg("plc_port")}), then, once '
                f'MotoROS2 of /{ARM} answers, the right HC10, MoveIt, the pick and place server '
                'and the orchestrator. Teach pendant in hand, key on REMOTE.'))
        domain = os.environ.get('ROS_DOMAIN_ID', '').strip()
        if domain not in ('', '0'):
            actions.append(LogInfo(
                msg=f'Warning: ROS_DOMAIN_ID={domain} in this terminal. MotoROS2 is seen only in '
                    'its own domain (a terminal left from a rehearsal?).'))
        conveyor = _launch('montrac_bringup', 'montrac.launch.py',
                           {'hardware': 'real', 'plc_host': plc_host,
                            'plc_port': arg('plc_port'),
                            'faulty_sensors': arg('faulty_sensors')})
        arm = _launch('mfja_yaskawa_bringup', 'yaskawa_real.launch.py', {'robot_model': 'hc10'})

    wait = Node(package='mfja_yaskawa_bringup', executable='wait_motoros2.py',
                name='wait_motoros2', arguments=['--robot', 'right'], output='screen')
    after_motoros2 = [] if rehearsal else [arm]
    after_motoros2 += [
        _launch('mfja_yaskawa_bringup', 'yaskawa_moveit.launch.py',
                {'robot': 'right', 'rviz': arg('rviz')}),
        Node(package='mfja_yaskawa_pick_place', executable='pick_place_server',
             arguments=['--config', places] if places else [], output='screen'),
        _launch('pge_orchestrator', 'orchestrator.launch.py', {}),
    ]

    if _as_bool(arg('start_arm')):
        # Real arm: start_arm.py stays, to end point-queue mode after Ctrl+C; it needs the time
        # for ros2_control to stop first.
        start_arm = Node(package='mfja_yaskawa_bringup', executable='start_arm.py',
                         name='start_arm', output='screen', sigterm_timeout='20',
                         arguments=['--robot', 'right'] + ([] if rehearsal else ['--stay']))

        def after_start_arm(event, _context):
            if event.returncode != 0:
                return [LogInfo(msg='The arm was not started (reason above); the rest of the '
                                    'cell runs. Remove the cause, then Ctrl+C and launch again.')]
            if rehearsal:
                return [LogInfo(msg=f'Cell ready. START the cycle in another terminal: {START}')]
            return []

        after_motoros2 += [
            start_arm,
            RegisterEventHandler(OnProcessExit(target_action=start_arm, on_exit=after_start_arm)),
        ]
    else:
        after_motoros2.append(LogInfo(
            msg=f'start_arm:=false: /{ARM}/arm_controller stays inactive. Start the arm by hand '
                '(start_point_queue_mode, then activation: Yaskawa README, steps 3 and 4).'))

    def after_wait(event, _context):
        if event.returncode != 0:
            return [LogInfo(msg='MotoROS2 not seen: the arm, MoveIt, the pick and place server '
                                'and the orchestrator are not started.')]
        return after_motoros2

    actions.append(conveyor)
    if rehearsal:
        # The MotoROS2 imitation comes with the mock arm.
        actions.append(arm)
    actions += [wait, RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=after_wait))]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('plc_host', default_value='',
                              description='Address of the Montrac PLC (platform wiki). Needed '
                                          'unless rehearsal:=true.'),
        DeclareLaunchArgument('plc_port', default_value='502',
                              description='Modbus TCP port of the Montrac PLC.'),
        DeclareLaunchArgument('faulty_sensors', default_value='',
                              description='Montrac sensors known not to work, for instance '
                                          'PS22,CPI8 (montrac_bringup). Empty: none.'),
        DeclareLaunchArgument('start_arm', default_value='true',
                              description='true: start point-queue mode and activate '
                                          'arm_controller once the arm is read (the arm holds '
                                          'its position); false: by hand.'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz window of MoveIt.'),
        DeclareLaunchArgument('places_file', default_value='',
                              description='Places of the arm (default: montrac_cycle.yaml of '
                                          'mfja_yaskawa_pick_place, the taught places).'),
        DeclareLaunchArgument('rehearsal', default_value='false',
                              description='true: no hardware; mock arm and the Montrac in '
                                          'Gazebo.'),
        DeclareLaunchArgument('gui', default_value='false',
                              description='Gazebo window of the rehearsal.'),
        OpaqueFunction(function=_setup),
    ])
