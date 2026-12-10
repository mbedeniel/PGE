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

"""HMI of the cell: the bridge node, which serves the page and talks to the orchestrator only.

    ros2 launch pge_hmi hmi.launch.py                    then open http://localhost:8080
    ros2 launch pge_hmi hmi.launch.py port:=8081

Start the orchestrator separately (pge_orchestrator, pge_gazebo or pge_bringup); the page waits
for it and says so.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('pge_hmi'))
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(share / 'config' / 'hmi.yaml'),
                              description='settings of the HMI bridge'),
        DeclareLaunchArgument('host', default_value='localhost',
                              description='address of the page; localhost: this PC only'),
        DeclareLaunchArgument('port', default_value='8080', description='port of the page'),
        DeclareLaunchArgument('orchestrator_namespace', default_value='orchestrator',
                              description='namespace of the orchestrator'),
        Node(package='pge_hmi', executable='hmi_bridge', name='hmi_bridge', namespace='hmi',
             output='screen',
             parameters=[LaunchConfiguration('params_file'), {
                 'host': LaunchConfiguration('host'),
                 'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                 'orchestrator_namespace': LaunchConfiguration('orchestrator_namespace'),
             }]),
    ])
