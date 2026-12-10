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

"""The launch of the real cell: its arguments, and what it starts first, without starting it."""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import RegisterEventHandler
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
import pytest

LAUNCH_FILE = Path(__file__).resolve().parents[1] / 'launch' / 'real_cell.launch.py'


def _module():
    spec = importlib.util.spec_from_file_location('real_cell_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _setup(**arguments):
    module = _module()
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = arguments.get(
                action.name, action.default_value[0].text if action.default_value else '')
    return module._setup(context)


def _needs(*packages):
    for package in packages:
        try:
            get_package_share_directory(package)
        except PackageNotFoundError:
            pytest.skip(f'{package} is not installed')


def _included(actions):
    names = []
    for action in actions:
        if isinstance(action, IncludeLaunchDescription):
            source = action.launch_description_source
            source.get_launch_description(LaunchContext())  # resolves its location
            names.append(Path(source.location).name)
    return names


def test_arguments_and_no_address_by_default():
    declared = {a.name: a for a in _module().generate_launch_description().entities
                if isinstance(a, DeclareLaunchArgument)}
    assert set(declared) == {'plc_host', 'plc_port', 'faulty_sensors', 'start_arm', 'rviz',
                             'places_file', 'rehearsal', 'gui'}
    assert declared['plc_host'].default_value[0].text == ''
    assert declared['faulty_sensors'].default_value[0].text == ''
    assert declared['rehearsal'].default_value[0].text == 'false'


def test_real_cell_refuses_to_start_without_the_plc_address():
    with pytest.raises(RuntimeError, match='plc_host'):
        _setup()


def test_real_cell_starts_the_montrac_then_waits_for_motoros2():
    _needs('montrac_bringup', 'mfja_yaskawa_bringup', 'pge_orchestrator')
    actions = _setup(plc_host='plc.example')
    assert _included(actions) == ['montrac.launch.py']
    nodes = [a for a in actions if isinstance(a, Node)]
    assert [n.node_executable for n in nodes] == ['wait_motoros2.py']
    assert sum(isinstance(a, RegisterEventHandler) for a in actions) == 1


def test_faulty_sensors_reach_the_montrac_launch():
    _needs('montrac_bringup', 'mfja_yaskawa_bringup', 'pge_orchestrator')
    actions = _setup(plc_host='plc.example', faulty_sensors='PS22,CPI8')
    include = next(a for a in actions if isinstance(a, IncludeLaunchDescription))
    context = LaunchContext()

    def text(value):
        # A launch argument is given as text or as substitutions.
        return perform_substitutions(context, normalize_to_list_of_substitutions(value))

    arguments = {text(name): text(value) for name, value in include.launch_arguments}
    assert arguments['faulty_sensors'] == 'PS22,CPI8'


def test_rehearsal_starts_the_mock_arm_with_the_gazebo_montrac():
    _needs('montrac_gazebo', 'mfja_yaskawa_bringup', 'pge_orchestrator')
    actions = _setup(rehearsal='true')
    assert _included(actions) == ['montrac_gazebo.launch.py', 'yaskawa_mock.launch.py']
