"""pick_place_server with a stand-in for the motions of Cell: goals, feedback, cancel, checks."""

from pathlib import Path
import threading
import time

import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger

from action_msgs.msg import GoalStatus
from mfja_yaskawa_interfaces.action import PickPlace
from mfja_yaskawa_pick_place.config import load_config
from mfja_yaskawa_pick_place.cycle import Cancelled
from mfja_yaskawa_pick_place.server import PickPlaceServer

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'montrac_cycle.yaml'


class Motions:
    """Same methods as Cell, each stage takes stage_s seconds and honours should_stop()."""

    def __init__(self):
        self.should_stop = None
        self.on_stage = None
        self.calls = []
        self.ready = True
        self.fail_at = None
        self.stage_s = 0.02

    def _stage(self, stage, place=''):
        end = time.monotonic() + self.stage_s
        while time.monotonic() < end:
            if self.should_stop is not None and self.should_stop():
                raise Cancelled('stop requested')
            time.sleep(0.005)
        if stage == self.fail_at:
            raise RuntimeError(f'{stage}: the TCP is 12.0 mm from its target (did the arm '
                               'follow?).')
        self.calls.append((stage, place))
        if self.on_stage is not None:
            self.on_stage(stage, place)

    def check_ready(self, motion=True):
        self.calls.append(('check_ready', ''))
        if not self.ready:
            raise RuntimeError('MotoROS2 reports that motion is not possible.')

    def gripper_request(self, request, stage):
        self._stage(stage)

    def find_model_frame(self):
        self.calls.append(('frames', ''))

    def resolve_places(self, names):
        self.calls.append(('places', ','.join(names)))

    def allow_cube_contacts(self):
        self.calls.append(('contacts', ''))

    def go_pose(self, name):
        self._stage(name)

    def pick_and_place(self, phase, source, destination):
        for stage in ('approach', 'descend', 'grasp', 'lift'):
            self._stage(stage, source)
        self._stage('home')
        for stage in ('approach', 'lower', 'release', 'retract'):
            self._stage(stage, destination)
        self._stage('home')


@pytest.fixture
def setup():
    rclpy.init()
    node = rclpy.create_node('pick_place_server')
    client_node = rclpy.create_node('client')
    motions = Motions()
    server = PickPlaceServer(node, motions, load_config(CONFIG))
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    executor.add_node(client_node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    client = ActionClient(client_node, PickPlace, '/yaskawa_RIGHT/pick_place')
    assert client.wait_for_server(timeout_sec=5.0)
    yield motions, server, client, client_node
    executor.shutdown()
    node.destroy_node()
    client_node.destroy_node()
    rclpy.shutdown()


def wait(future, timeout=10.0):
    end = time.monotonic() + timeout
    while not future.done():
        assert time.monotonic() < end, 'no answer'
        time.sleep(0.01)
    return future.result()


def send(client, pick, place, feedback=None):
    handle = wait(client.send_goal_async(PickPlace.Goal(pick_station=pick, place_station=place),
                                         feedback_callback=feedback))
    assert handle.accepted
    return handle


def test_goal_moves_the_cube_and_reports_each_stage(setup):
    motions, server, client, _ = setup
    stages = []
    handle = send(client, 'YR1', 'MR1', lambda msg: stages.append(
        (msg.feedback.stage, msg.feedback.place)))
    result = wait(handle.get_result_async())
    assert result.status == GoalStatus.STATUS_SUCCEEDED and result.result.success
    assert 'YR1' in result.result.message and 'MR1' in result.result.message
    assert ('grasp', 'YR1') in motions.calls and ('release', 'MR1') in motions.calls
    assert motions.calls[0] == ('check_ready', '')
    assert motions.calls[-1] == ('home', '')
    time.sleep(0.1)
    assert ('grasp', 'YR1') in stages and ('release', 'MR1') in stages


def test_preparation_happens_once(setup):
    motions, _, client, _ = setup
    for pick, place in (('YR1', 'MR1'), ('MR1', 'YR3')):
        assert wait(send(client, pick, place).get_result_async()).result.success
    assert [c for c in motions.calls if c[0] == 'frames'] == [('frames', '')]
    assert ('places', 'YR1,YR2,YR3,MR1,MR2') in motions.calls


@pytest.mark.parametrize('pick, place, message', [
    ('YR9', 'MR1', "pick_station 'YR9': unknown place"),
    ('MR2', 'MR2', 'both MR2'),
])
def test_invalid_goal_is_aborted_with_the_reason(setup, pick, place, message):
    motions, _, client, _ = setup
    result = wait(send(client, pick, place).get_result_async())
    assert result.status == GoalStatus.STATUS_ABORTED and not result.result.success
    assert message in result.result.message
    assert motions.calls == []


def test_cancel_stops_the_motion_at_once(setup):
    motions, _, client, _ = setup
    motions.stage_s = 0.3
    handle = send(client, 'YR1', 'MR1')
    time.sleep(0.5)
    started = time.monotonic()
    wait(handle.cancel_goal_async())
    result = wait(handle.get_result_async())
    assert time.monotonic() - started < 1.0
    assert result.status == GoalStatus.STATUS_CANCELED and not result.result.success
    assert 'motion in progress was stopped' in result.result.message
    assert ('release', 'MR1') not in motions.calls


def test_failure_of_a_motion_aborts_the_goal(setup):
    motions, _, client, _ = setup
    motions.fail_at = 'lower'
    result = wait(send(client, 'MR1', 'YR3').get_result_async())
    assert result.status == GoalStatus.STATUS_ABORTED
    assert 'lower: the TCP is 12.0 mm' in result.result.message


def test_second_goal_is_refused_while_one_runs(setup):
    motions, _, client, _ = setup
    motions.stage_s = 0.2
    first = send(client, 'YR1', 'MR1')
    time.sleep(0.3)
    second = wait(client.send_goal_async(PickPlace.Goal(pick_station='YR2', place_station='MR2')))
    assert not second.accepted
    wait(first.cancel_goal_async())
    wait(first.get_result_async())


def test_check_ready_service(setup):
    motions, _, _, client_node = setup
    service = client_node.create_client(Trigger, '/yaskawa_RIGHT/pick_place/check_ready')
    assert service.wait_for_service(timeout_sec=5.0)
    assert wait(service.call_async(Trigger.Request())).success
    motions.ready = False
    answer = wait(service.call_async(Trigger.Request()))
    assert not answer.success and 'motion is not possible' in answer.message
