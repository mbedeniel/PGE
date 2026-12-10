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

"""The orchestrator node against the fake cell, through the HMI services and the state topic."""

import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger

from pge_orchestrator.fake_cell import FakeCell
from pge_orchestrator.orchestrator_node import Orchestrator
from pge_orchestrator_interfaces.msg import CycleState
from pge_orchestrator_interfaces.srv import StartCycle


class Cell:
    """Fake cell, orchestrator and an HMI client in one process."""

    def __init__(self, loading_timeout_s=30.0, fake=(), orchestrator=()):
        rclpy.init()
        self.fake = FakeCell(parameter_overrides=[
            Parameter('stage_s', value=0.05), Parameter('trip_s', value=0.3),
            Parameter('leave_s', value=0.2), *fake])
        self.orchestrator = Orchestrator(namespace='orchestrator', parameter_overrides=[
            Parameter('timeout_s.loading', value=loading_timeout_s),
            Parameter('state_period_s', value=0.2), *orchestrator])
        self.hmi = rclpy.create_node('hmi')
        self.states = []
        self.last = None
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.hmi.create_subscription(CycleState, '/orchestrator/state', self._on_state, latched)
        self.clients = {name: self.hmi.create_client(kind, f'/orchestrator/{name}')
                        for name, kind in (('start', StartCycle), ('stop', Trigger),
                                           ('reset', Trigger))}
        # As in use: the fake cell and the orchestrator each on the single-threaded executor of
        # its main, spun by a thread of its own.
        self.fake_executor = SingleThreadedExecutor()
        self.fake_executor.add_node(self.fake)
        self.executor = SingleThreadedExecutor()
        for node in (self.orchestrator, self.hmi):
            self.executor.add_node(node)
        machine = self.orchestrator.machine
        self.machine_threads = [threading.Thread(target=machine.run, daemon=True),
                                threading.Thread(target=machine.safety_monitor, daemon=True)]
        self.spin_threads = [threading.Thread(target=self.executor.spin, daemon=True),
                             threading.Thread(target=self.fake_executor.spin, daemon=True)]
        for thread in self.spin_threads + self.machine_threads:
            thread.start()
        self.wait(lambda: self.last is not None, 'first state')

    def _on_state(self, msg):
        self.last = msg
        if not self.states or self.states[-1] != msg.state:
            self.states.append(msg.state)

    def close(self):
        self.orchestrator.machine.shutdown()
        for thread in self.machine_threads:
            thread.join(5.0)
        self.executor.shutdown()
        self.fake_executor.shutdown()
        for node in (self.fake, self.orchestrator, self.hmi):
            node.destroy_node()
        rclpy.shutdown()

    def wait(self, condition, what, timeout=20.0):
        end = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < end, f'{what}: not within {timeout} s; states {self.states}'
            time.sleep(0.02)

    def call(self, name, request):
        client = self.clients[name]
        self.wait(client.service_is_ready, f'service {name}')
        future = client.call_async(request)
        self.wait(future.done, f'answer of {name}')
        return future.result()

    def start(self, shuttle=0, source='YR1', station='MR1', destination='YR3'):
        return self.call('start', StartCycle.Request(
            shuttle=shuttle, source=source, station=station, destination=destination))

    def wait_state(self, state, timeout=20.0):
        self.wait(lambda: self.last is not None and self.last.state == state, state, timeout)
        return self.last


@pytest.fixture
def cell():
    c = Cell()
    yield c
    c.close()


def test_nominal_cycle(cell):
    answer = cell.start()
    assert answer.success, answer.message
    cell.wait(lambda: 'DONE' in cell.states and cell.last.state == 'IDLE', 'end of the cycle')
    assert cell.states == ['IDLE', 'VERIFYING', 'CALLING_SHUTTLE', 'LOADING', 'CIRCULATING',
                           'UNLOADING', 'DONE', 'IDLE']
    assert cell.last.shuttle == 1          # 0 = closest free shuttle: the supervision gave NAV_1
    assert cell.last.error_code == ''
    shuttle = cell.fake.shuttles['NAV_1']
    assert (shuttle.section, shuttle.target) == ('T1_P1', 'T1_P1')
    assert cell.fake.supervision


def test_invalid_start_is_refused_and_stays_idle(cell):
    answer = cell.start(station='MR3')
    assert not answer.success and 'station MR3: unknown' in answer.message
    time.sleep(0.3)
    assert cell.last.state == 'IDLE' and cell.states == ['IDLE']


def test_stop_during_loading_then_reset(cell):
    cell.fake.set_parameters([Parameter('stage_s', value=0.5)])
    assert cell.start().success
    cell.wait_state('LOADING')
    time.sleep(0.6)
    answer = cell.call('stop', Trigger.Request())
    assert answer.success, answer.message
    cell.wait_state('ERROR')
    cell.wait(lambda: 'Press RESET' in cell.last.message, 'safe stop')
    assert (cell.last.error_code, cell.last.error_state) == ('ABORTED', 'LOADING')
    assert not cell.fake.supervision and not any(cell.fake.stops.values())
    assert not cell.fake.busy                       # the pick and place goal was cancelled
    answer = cell.call('reset', Trigger.Request())
    assert answer.success, answer.message
    cell.wait_state('IDLE')
    assert cell.fake.supervision and cell.last.error_code == ''


def test_arm_not_ready(cell):
    cell.fake.set_parameters([Parameter('arm_ready', value=False)])
    assert cell.start().success
    cell.wait_state('ERROR')
    assert (cell.last.error_code, cell.last.error_state) == ('NOT_READY', 'VERIFYING')
    cell.wait(lambda: 'Press RESET' in cell.last.message, 'safe stop')
    assert 'Yaskawa not ready' in cell.last.message
    assert cell.call('reset', Trigger.Request()).success
    cell.wait_state('IDLE')


def test_shuttle_call_failure(cell):
    cell.fake.set_parameters([Parameter('fail_shuttle', value=True)])
    assert cell.start(shuttle=1).success
    cell.wait_state('ERROR')
    assert (cell.last.error_code, cell.last.error_state) == ('SHUTTLE_CALL_FAILED',
                                                             'CALLING_SHUTTLE')


def test_unloading_failure(cell):
    def fail_second_goal():
        cell.wait_state('CIRCULATING')
        cell.fake.set_parameters([Parameter('fail_pick_place', value=True)])
    threading.Thread(target=fail_second_goal, daemon=True).start()
    assert cell.start().success
    cell.wait_state('ERROR')
    assert (cell.last.error_code, cell.last.error_state) == ('UNLOADING_FAILED', 'UNLOADING')


def test_reset_and_stop_are_refused_when_they_mean_nothing(cell):
    assert not cell.call('reset', Trigger.Request()).success
    answer = cell.call('stop', Trigger.Request())
    assert not answer.success and 'No cycle running' in answer.message


def test_timeout_of_loading():
    cell = Cell(loading_timeout_s=1.0)
    try:
        cell.fake.set_parameters([Parameter('stage_s', value=1.0)])
        assert cell.start().success
        cell.wait_state('ERROR')
        assert (cell.last.error_code, cell.last.error_state) == ('TIMEOUT_LOADING', 'LOADING')
        cell.wait(lambda: not cell.fake.busy, 'goal cancelled', 5.0)
    finally:
        cell.close()


def test_a_shuttle_counted_twice_is_refused():
    """The supervision tracks two shuttles, one is on the conveyor (phantom): NOT_READY."""
    cell = Cell(fake=[Parameter('shuttles', value=2)])
    try:
        assert cell.start().success
        cell.wait_state('ERROR')
        assert (cell.last.error_code, cell.last.error_state) == ('NOT_READY', 'VERIFYING')
        cell.wait(lambda: 'tracks 2 shuttle(s) (NAV_1, NAV_2)' in cell.last.message, 'reason')
        assert 'reset_tracking' in cell.last.message
    finally:
        cell.close()


def test_a_released_shuttle_that_stays_on_the_post():
    """Released at MR1, the shuttle does not leave the post: TRANSPORT_FAILED with the reason."""
    cell = Cell(fake=[Parameter('leave_s', value=100.0)],
                orchestrator=[Parameter('shuttle_leave_timeout_s', value=1.0)])
    try:
        assert cell.start().success
        cell.wait_state('ERROR')
        assert (cell.last.error_code, cell.last.error_state) == \
            ('TRANSPORT_FAILED', 'CIRCULATING'), cell.last.message
        cell.wait(lambda: 'sensor PS22 on the post' in cell.last.message, 'reason')
        assert 'supervision: NAV_1 on T1_P1' in cell.last.message
    finally:
        cell.close()


def test_called_back_once_the_supervision_saw_it_leave():
    """Off its post sensor but still tracked at MR1 for 1.5 s: the call back waits (else the
    fake cell refuses it, as the real supervision would count the shuttle twice)."""
    cell = Cell(fake=[Parameter('next_sensor_s', value=1.5)])
    try:
        assert cell.start().success
        cell.wait(lambda: 'DONE' in cell.states and cell.last.state == 'IDLE', 'end of the cycle')
        assert 'ERROR' not in cell.states
    finally:
        cell.close()
