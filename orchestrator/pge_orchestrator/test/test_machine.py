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

"""State machine and safety monitor with fake functions (no ROS)."""

import threading
import time

import pytest

from pge_orchestrator.machine import (
    ACTIVE_STATES, check_parameters, CycleParameters, FAIL_CODES, State, StateMachine,
)

TIMEOUTS = {state: 5.0 for state in ACTIVE_STATES}
START = CycleParameters(shuttle=0, source='YR1', station='MR1', destination='YR3')


class Functions:
    """The seven functions of the specification; results and blocking chosen per test."""

    def __init__(self, params):
        self.params = params
        self.machine = None
        self.calls = []
        self.results = {}
        self.block = set()           # functions that wait until stop_requested
        self.starts = [START]
        self.errors = []
        self.handle_error_results = [True]

    def _run(self, name, *args):
        self.calls.append((name, *args))
        if name in self.block:
            self.machine.stop_requested.wait(10.0)
            return False
        result = self.results.get(name, True)
        if isinstance(result, Exception):
            raise result
        return result

    def wait_start(self):
        if not self.starts:
            self.machine.shutdown()
            return False
        start = self.starts.pop(0)
        if start is None:
            return False
        self.params.set(start)
        self.calls.append(('wait_start',))
        return True

    def verify(self):
        return self._run('verify')

    def call_shuttle(self, shuttle, station):
        ok = self._run('call_shuttle', shuttle, station)
        if ok and shuttle == 0:
            self.params.shuttle = 2   # the supervision chose NAV_2
        return ok

    def pick_place(self, pick_station, place_station):
        return self._run('pick_place', pick_station, place_station)

    def circulate_shuttle(self, shuttle, stations):
        return self._run('circulate_shuttle', shuttle, list(stations))

    def report_done(self):
        self.calls.append(('report_done',))
        return True

    def handle_error(self, code):
        self.errors.append((code, self.machine.error_state))
        result = self.handle_error_results.pop(0) if self.handle_error_results else True
        if not self.handle_error_results and not result:
            self.handle_error_results = [True]
        return result


def make(**changes):
    params = CycleParameters()
    functions = Functions(params)
    states = []
    machine = StateMachine(functions, params, changes.pop('timeouts', TIMEOUTS),
                           publish=lambda status: states.append(status['state']),
                           monitor_period_s=0.01, error_retry_s=0.01)
    functions.machine = machine
    return machine, functions, states


def run(machine, timeout=10.0):
    monitor = threading.Thread(target=machine.safety_monitor, daemon=True)
    monitor.start()
    main = threading.Thread(target=machine.run, daemon=True)
    main.start()
    main.join(timeout)
    machine.shutdown()
    monitor.join(1.0)
    assert not main.is_alive(), 'the machine did not stop'


def visited(states):
    """States in the order entered, without repeats."""
    out = []
    for state in states:
        if not out or out[-1] != state:
            out.append(state)
    return out


def test_nominal_cycle_calls_the_functions_of_the_specification():
    machine, functions, states = make()
    run(machine)
    assert functions.calls == [
        ('wait_start',),
        ('verify',),
        ('call_shuttle', 0, 'MR1'),
        ('pick_place', 'YR1', 'MR1'),
        ('circulate_shuttle', 2, ['MR1']),   # the shuttle given by call_shuttle
        ('pick_place', 'MR1', 'YR3'),
        ('report_done',),
    ]
    assert visited(states) == ['IDLE', 'VERIFYING', 'CALLING_SHUTTLE', 'LOADING', 'CIRCULATING',
                               'UNLOADING', 'DONE', 'IDLE']
    assert functions.errors == []


@pytest.mark.parametrize('function, state', [
    ('verify', State.VERIFYING),
    ('call_shuttle', State.CALLING_SHUTTLE),
    ('circulate_shuttle', State.CIRCULATING),
])
def test_false_leads_to_error_with_the_code_of_the_state(function, state):
    machine, functions, states = make()
    functions.results[function] = False
    run(machine)
    assert functions.errors == [(FAIL_CODES[state], state.value)]
    assert visited(states)[-3:] == [state.value, 'ERROR', 'IDLE']
    assert ('report_done',) not in functions.calls


def test_loading_and_unloading_failures_are_told_apart():
    machine, functions, _ = make()
    functions.results['pick_place'] = False
    run(machine)
    assert functions.errors == [('LOADING_FAILED', 'LOADING')]

    machine, functions, _ = make()
    first = []

    def pick_place(pick, place):
        first.append(pick)
        return len(first) == 1
    functions.pick_place = pick_place
    run(machine)
    assert functions.errors == [('UNLOADING_FAILED', 'UNLOADING')]


def test_a_function_that_raises_has_failed():
    machine, functions, _ = make()
    functions.results['verify'] = RuntimeError('no arm')
    run(machine)
    assert functions.errors == [('NOT_READY', 'VERIFYING')]
    assert 'verify(): RuntimeError: no arm' in machine.message


def test_timeout_interrupts_the_running_function():
    timeouts = dict(TIMEOUTS, **{State.LOADING: 0.2})
    machine, functions, _ = make(timeouts=timeouts)
    functions.block.add('pick_place')
    started = time.monotonic()
    run(machine)
    assert functions.errors == [('TIMEOUT_LOADING', 'LOADING')]
    assert time.monotonic() - started < 3.0
    assert ('circulate_shuttle', 2, ['MR1']) not in functions.calls


def test_stop_on_the_hmi_aborts_the_cycle():
    machine, functions, _ = make()
    functions.block.add('circulate_shuttle')

    def press_stop():
        while machine.state != State.CIRCULATING:
            time.sleep(0.01)
        assert machine.request_abort()[0]
    threading.Thread(target=press_stop, daemon=True).start()
    run(machine)
    assert functions.errors == [('ABORTED', 'CIRCULATING')]


def test_stop_is_refused_outside_a_cycle():
    machine, _, _ = make()
    accepted, message = machine.request_abort()
    assert not accepted and 'No cycle running' in message


def test_refused_start_stays_in_idle():
    machine, functions, states = make()
    functions.starts = [None, START]
    run(machine)
    assert functions.calls[0] == ('wait_start',)
    assert visited(states)[:2] == ['IDLE', 'VERIFYING']
    assert functions.calls.count(('wait_start',)) == 1


def test_error_stays_until_handle_error_returns_true():
    machine, functions, states = make()
    functions.results['verify'] = False
    functions.handle_error_results = [False, False, True]
    run(machine)
    assert [code for code, _ in functions.errors] == ['NOT_READY'] * 3
    assert visited(states)[-2:] == ['ERROR', 'IDLE']
    assert machine.error_code == ''


def test_two_cycles_in_a_row():
    machine, functions, _ = make()
    functions.starts = [START, CycleParameters(1, 'YR2', 'MR2', 'YR1')]
    run(machine)
    assert functions.calls.count(('report_done',)) == 2
    assert ('call_shuttle', 1, 'MR2') in functions.calls
    assert ('pick_place', 'MR2', 'YR1') in functions.calls


def test_every_active_state_needs_a_timeout():
    with pytest.raises(ValueError, match='LOADING'):
        StateMachine(None, CycleParameters(),
                     {s: 1.0 for s in ACTIVE_STATES if s != State.LOADING})


@pytest.mark.parametrize('params, message', [
    (CycleParameters(0, 'YR1', 'MR1', 'YR3'), None),
    (CycleParameters(3, 'YR2', 'MR2', 'YR2'), None),
    (CycleParameters(4, 'YR1', 'MR1', 'YR3'), 'shuttle 4'),
    (CycleParameters(-1, 'YR1', 'MR1', 'YR3'), 'shuttle -1'),
    (CycleParameters(1, 'MR1', 'MR1', 'YR3'), "source 'MR1': expected a table spot"),
    (CycleParameters(1, 'YR1', 'YR2', 'YR3'), "station 'YR2': expected a Montrac station"),
    (CycleParameters(1, 'YR1', 'MR3', 'YR3'), 'station MR3: unknown'),
    (CycleParameters(1, 'YR1', 'MR1', 'YR7'), 'destination YR7: unknown'),
    (CycleParameters(1, 'YR1', 'MR1', ''), "destination '': expected a table spot"),
])
def test_start_parameters(params, message):
    reason = check_parameters(params, ['YR1', 'YR2', 'YR3'], ['MR1', 'MR2'])
    if message is None:
        assert reason is None
    else:
        assert message in reason
