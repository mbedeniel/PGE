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

"""Orchestrator in /orchestrator; with fake_cell:=true, the fake Yaskawa and Montrac too.

    ros2 launch pge_orchestrator orchestrator.launch.py
    ros2 launch pge_orchestrator orchestrator.launch.py fake_cell:=true
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('pge_orchestrator'))
    return LaunchDescription([
        DeclareLaunchArgument('params_file',
                              default_value=str(share / 'config' / 'orchestrator.yaml'),
                              description='settings of the orchestrator'),
        DeclareLaunchArgument('fake_cell', default_value='false',
                              description='true: also start the fake Yaskawa and Montrac '
                                          '(no hardware, for the HMI and the tests)'),
        Node(package='pge_orchestrator', executable='orchestrator', name='orchestrator',
             namespace='orchestrator', output='screen',
             parameters=[LaunchConfiguration('params_file')]),
        Node(package='pge_orchestrator', executable='fake_cell', name='fake_cell', output='screen',
             condition=IfCondition(LaunchConfiguration('fake_cell'))),
    ])
