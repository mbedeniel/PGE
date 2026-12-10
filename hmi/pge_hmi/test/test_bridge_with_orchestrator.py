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

"""The bridge node against the real orchestrator node and its fake cell, as the page uses it.

Fake cell, orchestrator and bridge run in this process; the test talks to the bridge over
WebSocket with the messages of the page.
"""

import asyncio
import threading
import time

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.parameter import Parameter

from pge_hmi.bridge_node import HmiBridge
from pge_hmi.client import HmiClient
from pge_orchestrator.fake_cell import FakeCell
from pge_orchestrator.orchestrator_node import Orchestrator

STATE = '/orchestrator/state'


class Cell:
    """Fake cell and orchestrator on one executor, as in pge_orchestrator's tests; the bridge on
    an executor of its own, as in use, where it is a process of its own."""

    def __init__(self):
        rclpy.init()
        self.fake = FakeCell(parameter_overrides=[
            Parameter('stage_s', value=0.05), Parameter('trip_s', value=0.3),
            Parameter('leave_s', value=0.2)])
        self.orchestrator = Orchestrator(namespace='orchestrator', parameter_overrides=[
            Parameter('state_period_s', value=0.2)])
        self.bridge = HmiBridge(namespace='hmi', parameter_overrides=[
            Parameter('host', value='localhost'), Parameter('port', value=0)])
        self.bridge.start()
        self.executor = MultiThreadedExecutor(num_threads=8)
        for node in (self.fake, self.orchestrator):
            self.executor.add_node(node)
        self.bridge_executor = SingleThreadedExecutor()
        self.bridge_executor.add_node(self.bridge)
        machine = self.orchestrator.machine
        self.machine_threads = [threading.Thread(target=machine.run, daemon=True),
                                threading.Thread(target=machine.safety_monitor, daemon=True)]
        self.spin_threads = [threading.Thread(target=self.executor.spin, daemon=True),
                             threading.Thread(target=self.bridge_executor.spin, daemon=True)]
        for thread in self.spin_threads + self.machine_threads:
            thread.start()

    @property
    def port(self):
        return self.bridge.server.port

    def close(self):
        self.orchestrator.machine.shutdown()
        for thread in self.machine_threads:
            thread.join(5.0)
        self.bridge.stop()
        self.executor.shutdown()
        self.bridge_executor.shutdown()
        for node in (self.fake, self.orchestrator, self.bridge):
            node.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def cell():
    c = Cell()
    yield c
    c.close()


class Page:
    """What the page does: one subscription to the state, service calls; every state is kept."""

    def __init__(self, client, cell):
        self.client = client
        self.cell = cell
        self.seen = []          # states in the order received, consecutive repeats dropped
        self.last = None        # last state message

    def _record(self, message):
        if isinstance(message, dict) and message.get('op') == 'publish' \
                and message.get('topic') == STATE:
            self.last = message['msg']
            name = self.last['state']
            if not self.seen or self.seen[-1] != name:
                self.seen.append(name)
                print(f'{time.monotonic():10.3f} page: {name} {self.last["function"]}', flush=True)
            return self.last
        return None

    def where(self):
        """The state at each layer, to tell which one stalls when a wait fails."""
        history = self.cell.bridge.gateway.history.get(STATE)
        bridge = history[-1]['state'] if history else None
        last = self.last or {}
        return (f'orchestrator now: {self.cell.orchestrator.machine.state.value}; '
                f'bridge last received: {bridge}; page last: {last.get("state")} '
                f'{last.get("function")} "{last.get("message")}"; page states: {self.seen}')

    async def call(self, service, args=None, ident='call', timeout=20.0):
        await self.client.send({'op': 'call_service', 'id': ident, 'service': service,
                                'args': args or {}})
        return await self.answer(ident, timeout)

    async def answer(self, ident, timeout=20.0):
        def arrived(message):
            self._record(message)
            return isinstance(message, dict) and message.get('id') == ident
        return await self._wait(arrived, timeout, f'answer {ident!r}')

    async def wait_state(self, state, timeout=20.0):
        def arrived(message):
            msg = self._record(message)
            return msg is not None and msg['state'] == state
        return (await self._wait(arrived, timeout, f'state {state}'))['msg']

    async def _wait(self, predicate, timeout, what):
        try:
            return await self.client.wait_for(predicate, timeout)
        except (TimeoutError, asyncio.TimeoutError):
            raise AssertionError(f'no {what} within {timeout} s; {self.where()}') from None

    async def start(self, station='MR1'):
        return await self.call('/orchestrator/start', {
            'shuttle': 0, 'source': 'YR1', 'station': station, 'destination': 'YR3'}, 'start')


def page(cell, scenario):
    async def run():
        client = await HmiClient.connect('localhost', cell.port)
        try:
            await client.send({'op': 'subscribe', 'topic': STATE})
            return await scenario(Page(client, cell))
        finally:
            await client.close()
    return asyncio.run(run())


def test_nominal_cycle_through_the_bridge(cell):
    async def scenario(hmi):
        await hmi.wait_state('IDLE')
        names = await hmi.call('/orchestrator/orchestrator/get_parameters',
                               {'names': ['table_spots', 'stations', 'max_shuttle']}, 'params')
        start = await hmi.start()
        await hmi.wait_state('DONE')
        last = await hmi.wait_state('IDLE')
        return names, start, hmi.seen, last

    names, start, seen, last = page(cell, scenario)
    values = names['values']['values']
    assert values[0]['string_array_value'] == ['YR1', 'YR2', 'YR3']
    assert values[1]['string_array_value'] == ['MR1', 'MR2']
    assert values[2]['integer_value'] == 3
    assert start['result'] is True and start['values']['success'], start
    assert seen[-7:] == ['VERIFYING', 'CALLING_SHUTTLE', 'LOADING', 'CIRCULATING', 'UNLOADING',
                         'DONE', 'IDLE']
    assert last['shuttle'] == 1 and last['error_code'] == ''
    assert set(last['stamp']) == {'sec', 'nanosec'}


def test_stop_then_reset_through_the_bridge(cell):
    cell.fake.set_parameters([Parameter('stage_s', value=0.5)])

    async def scenario(hmi):
        await hmi.start()
        await hmi.wait_state('LOADING')
        stop = await hmi.call('/orchestrator/stop', ident='stop')
        error = await hmi.wait_state('ERROR')
        reset = None
        for attempt in range(50):      # accepted once the safe stop is complete
            reset = await hmi.call('/orchestrator/reset', ident=f'reset{attempt}')
            if reset['values']['success']:
                break
            await asyncio.sleep(0.1)
        await hmi.wait_state('IDLE')
        return stop, error, reset

    stop, error, reset = page(cell, scenario)
    assert stop['values']['success'], stop
    assert (error['error_code'], error['error_state']) == ('ABORTED', 'LOADING')
    assert reset['values']['success'], reset


def test_refused_start_and_foreign_names(cell):
    async def scenario(hmi):
        # As the page does: the state first, then the parameters, then commands.
        await hmi.wait_state('IDLE')
        await hmi.call('/orchestrator/orchestrator/get_parameters',
                       {'names': ['table_spots']}, 'params')
        refused = await hmi.start(station='MR3')
        arm = await hmi.call('/yaskawa_RIGHT/pick_place/check_ready', ident='arm')
        await hmi.client.send({'op': 'subscribe', 'id': 'conveyor',
                               'topic': '/conveyor/navettes'})
        conveyor = await hmi.answer('conveyor')
        return refused, arm, conveyor

    refused, arm, conveyor = page(cell, scenario)
    assert refused['result'] is True and not refused['values']['success']
    assert 'MR3' in refused['values']['message']
    assert arm['result'] is False
    assert conveyor['op'] == 'status' and conveyor['level'] == 'error'
