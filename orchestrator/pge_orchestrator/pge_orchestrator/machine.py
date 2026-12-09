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

"""State machine of the orchestrator, without ROS.

Specification: "Machine a etats - Orchestrateur pick & place Yaskawa / Montrac", version 3
(9/12/2026). Every state calls one function; the boolean it returns chooses the transition:

    state            function                                true ->          false ->
    IDLE             wait_start()                            VERIFYING        IDLE
    VERIFYING        verify()                                CALLING_SHUTTLE  ERROR
    CALLING_SHUTTLE  call_shuttle(shuttle, station)          LOADING          ERROR
    LOADING          pick_place(source, station)             CIRCULATING      ERROR
    CIRCULATING      circulate_shuttle(shuttle, [station])   UNLOADING        ERROR
    UNLOADING        pick_place(station, destination)        DONE             ERROR
    DONE             report_done()                           IDLE             -
    ERROR            handle_error(code)                      IDLE             ERROR

While the machine is in an active state (VERIFYING to UNLOADING), safety_monitor() runs in the
background and watches three events: FAIL (the function of the state returned false), TIMEOUT
(the state lasted longer than its limit) and ABORT (the operator pressed Stop). The first event
sets the error code, sets stop_requested so that the running function returns at once, and the
machine goes to ERROR.

The functions are those of an object given to StateMachine (the ROS node, or a fake in the tests),
with these names and prototypes:

    wait_start() -> bool
    verify() -> bool
    call_shuttle(shuttle: int, station: str) -> bool
    pick_place(pick_station: str, place_station: str) -> bool
    circulate_shuttle(shuttle: int, stations: list[str]) -> bool
    report_done() -> bool
    handle_error(code: str) -> bool

The parameters of the cycle are one CycleParameters object shared by the machine and that
object: wait_start() fills it, call_shuttle() may set the shuttle it got.
"""

from dataclasses import asdict, dataclass
import enum
import re
import threading
import time


class State(str, enum.Enum):
    IDLE = 'IDLE'
    VERIFYING = 'VERIFYING'
    CALLING_SHUTTLE = 'CALLING_SHUTTLE'
    LOADING = 'LOADING'
    CIRCULATING = 'CIRCULATING'
    UNLOADING = 'UNLOADING'
    DONE = 'DONE'
    ERROR = 'ERROR'


class Event(str, enum.Enum):
    FAIL = 'FAIL'
    TIMEOUT = 'TIMEOUT'
    ABORT = 'ABORT'


ACTIVE_STATES = (State.VERIFYING, State.CALLING_SHUTTLE, State.LOADING, State.CIRCULATING,
                 State.UNLOADING)

# Next state when the function of the state returns true.
NEXT_STATE = {
    State.VERIFYING: State.CALLING_SHUTTLE,
    State.CALLING_SHUTTLE: State.LOADING,
    State.LOADING: State.CIRCULATING,
    State.CIRCULATING: State.UNLOADING,
    State.UNLOADING: State.DONE,
}

# Error code when the function of an active state returns false.
FAIL_CODES = {
    State.VERIFYING: 'NOT_READY',
    State.CALLING_SHUTTLE: 'SHUTTLE_CALL_FAILED',
    State.LOADING: 'LOADING_FAILED',
    State.CIRCULATING: 'TRANSPORT_FAILED',
    State.UNLOADING: 'UNLOADING_FAILED',
}
ABORTED = 'ABORTED'


def timeout_code(state):
    return f'TIMEOUT_{State(state).value}'


@dataclass
class CycleParameters:
    """Parameters chosen by the operator at START."""

    shuttle: int = 0          # 0: the closest free shuttle; n: NAV_n
    source: str = ''          # YR<n>: table spot of the cube at the start
    station: str = ''         # MR<n>: Montrac station, loading and unloading
    destination: str = ''     # YR<n>: table spot of the cube at the end

    def set(self, other):
        self.shuttle = int(other.shuttle)
        self.source = other.source
        self.station = other.station
        self.destination = other.destination


TABLE_SPOT = re.compile(r'^YR[1-9][0-9]*$')
MONTRAC_STATION = re.compile(r'^MR[1-9][0-9]*$')


def check_parameters(params, table_spots, stations, max_shuttle=3):
    """Reason why the parameters of a START are refused, or None if they are valid.

    table_spots and stations: names the cell knows (configuration of the orchestrator).
    """
    if not isinstance(params.shuttle, int) or isinstance(params.shuttle, bool) \
            or not 0 <= params.shuttle <= max_shuttle:
        return f'shuttle {params.shuttle!r}: expected 0 (closest free) or 1 to {max_shuttle}.'
    for field, value, pattern, known, what in (
            ('source', params.source, TABLE_SPOT, table_spots, 'table spot YR<n>'),
            ('station', params.station, MONTRAC_STATION, stations, 'Montrac station MR<n>'),
            ('destination', params.destination, TABLE_SPOT, table_spots, 'table spot YR<n>')):
        if not isinstance(value, str) or not pattern.match(value):
            return f'{field} {value!r}: expected a {what}.'
        if value not in known:
            return f'{field} {value}: unknown (known: {", ".join(known)}).'
    return None


class StateMachine:
    """Runs the cycle; run() and safety_monitor() each run in their own thread."""

    def __init__(self, functions, params, timeouts_s, publish=None, clock=time.monotonic,
                 monitor_period_s=0.1, error_retry_s=1.0):
        missing = [state.value for state in ACTIVE_STATES if state not in timeouts_s]
        if missing:
            raise ValueError(f'timeouts_s: no limit for {", ".join(missing)}.')
        self.functions = functions
        self.params = params
        self.timeouts_s = {State(state): float(limit) for state, limit in timeouts_s.items()}
        self._publish = publish or (lambda status: None)
        self._clock = clock
        self.monitor_period_s = monitor_period_s
        self.error_retry_s = error_retry_s

        # Set when an event is raised (or at shutdown): the running function must return.
        self.stop_requested = threading.Event()
        self.shutdown_requested = threading.Event()
        self._lock = threading.RLock()
        self.state = State.IDLE
        self.function = ''
        self.message = 'Waiting for START.'
        self.event = None
        self.error_code = ''
        self.error_state = ''
        self._armed = False
        self._abort = False
        self._entered = None

    # ------------------------------------------------------------------ status
    def status(self):
        with self._lock:
            return {
                'state': self.state.value, 'function': self.function,
                **asdict(self.params),
                'error_code': self.error_code, 'error_state': self.error_state,
                'message': self.message,
            }

    def inform(self, message):
        """Information for the operator (published with the state)."""
        with self._lock:
            self.message = message
        self._publish(self.status())

    def _go(self, state, function=''):
        with self._lock:
            self.state = state
            self.function = function
        self._publish(self.status())

    # ------------------------------------------------------------------ events
    def raise_event(self, event, code, state):
        """Record the first event of the cycle and ask the running function to stop."""
        with self._lock:
            if self.event is not None:
                return False
            self.event = Event(event)
            self.error_code = code
            self.error_state = State(state).value
            self.stop_requested.set()
        return True

    def request_abort(self):
        """Stop on the HMI. Returns (accepted, message)."""
        with self._lock:
            if self._armed and self.state in ACTIVE_STATES:
                self._abort = True
                return True, f'Stop requested in {self.state.value}.'
            if self.state == State.ERROR:
                return False, 'Already in ERROR: the cell is stopped.'
            return False, f'No cycle running (state {self.state.value}).'

    def _arm(self):
        with self._lock:
            self._armed = True
            self._abort = False
            self._entered = None
            self.event = None
            self.error_code = ''
            self.error_state = ''
            self.stop_requested.clear()

    def _disarm(self):
        with self._lock:
            self._armed = False
            self._entered = None

    def _enter(self, state):
        with self._lock:
            self._entered = (state, self._clock())

    def check_events(self):
        """One check of safety_monitor(): ABORT and TIMEOUT (FAIL comes with a result)."""
        with self._lock:
            if not self._armed or self.event is not None:
                return
            current = self._entered
            if self._abort:
                self.raise_event(Event.ABORT, ABORTED,
                                 current[0] if current else self.state)
                self.message = 'Stop pressed on the HMI.'
            elif current is not None:
                state, since = current
                limit = self.timeouts_s[state]
                if self._clock() - since > limit:
                    self.raise_event(Event.TIMEOUT, timeout_code(state), state)
                    self.message = f'{state.value} lasted more than {limit:.0f} s.'

    def safety_monitor(self):
        """Background loop: watches FAIL, TIMEOUT and ABORT while a cycle runs."""
        while not self.shutdown_requested.is_set():
            self.check_events()
            self.shutdown_requested.wait(self.monitor_period_s)

    # ------------------------------------------------------------------ states
    def call_of(self, state):
        """(text, callable) of the function of an active state, with the current parameters."""
        f, p = self.functions, self.params
        if state == State.VERIFYING:
            return 'verify()', f.verify
        if state == State.CALLING_SHUTTLE:
            return (f'call_shuttle({p.shuttle}, {p.station})',
                    lambda: f.call_shuttle(p.shuttle, p.station))
        if state == State.LOADING:
            return (f'pick_place({p.source}, {p.station})',
                    lambda: f.pick_place(p.source, p.station))
        if state == State.CIRCULATING:
            return (f'circulate_shuttle({p.shuttle}, [{p.station}])',
                    lambda: f.circulate_shuttle(p.shuttle, [p.station]))
        if state == State.UNLOADING:
            return (f'pick_place({p.station}, {p.destination})',
                    lambda: f.pick_place(p.station, p.destination))
        raise ValueError(f'{state} is not an active state.')

    def _call(self, text, function):
        with self._lock:
            self.function = text
        self._publish(self.status())
        try:
            return bool(function())
        except Exception as error:  # a function that raises has failed
            self.inform(f'{text}: {type(error).__name__}: {error}')
            return False

    def step(self):
        """Run the function of the current state and take the transition."""
        state = self.state
        if state == State.IDLE:
            if self._call('wait_start()', self.functions.wait_start):
                self._arm()
                self._go(State.VERIFYING)
            return
        if state in ACTIVE_STATES:
            if self.event is None:
                self._enter(state)
                text, function = self.call_of(state)
                ok = self._call(text, function)
                with self._lock:
                    self._entered = None
                if not ok:
                    self.raise_event(Event.FAIL, FAIL_CODES[state], state)
            self._go(State.ERROR if self.event is not None else NEXT_STATE[state])
            return
        if state == State.DONE:
            self._disarm()
            self._call('report_done()', self.functions.report_done)
            self._go(State.IDLE)
            return
        if state == State.ERROR:
            self._disarm()
            code = self.error_code
            if self._call(f'handle_error({code})', lambda: self.functions.handle_error(code)):
                with self._lock:
                    self.event = None
                    self.error_code = ''
                    self.error_state = ''
                self._go(State.IDLE)
            else:
                self.shutdown_requested.wait(self.error_retry_s)

    def run(self):
        """Main loop of the machine, until shutdown()."""
        self._publish(self.status())
        while not self.shutdown_requested.is_set():
            self.step()

    def shutdown(self):
        self.shutdown_requested.set()
        self.stop_requested.set()
