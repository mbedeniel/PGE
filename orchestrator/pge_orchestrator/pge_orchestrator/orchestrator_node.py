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

"""Orchestrator of the J1 cycle: the functions of the state machine over ROS 2.

    ros2 launch pge_orchestrator orchestrator.launch.py

Offers, in the namespace of the node (/orchestrator with the launch file), for the HMI:

  start   service pge_orchestrator_interfaces/srv/StartCycle   START with the cycle parameters
  stop    service std_srvs/srv/Trigger                         Stop (ABORT)
  reset   service std_srvs/srv/Trigger                         RESET (in ERROR, cell stopped)
  state   topic   pge_orchestrator_interfaces/msg/CycleState   state, function, error, message

Uses:

  Yaskawa (mfja_yaskawa_pick_place, pick_place_server), in /<arm_namespace>:
    pick_place               action mfja_yaskawa_interfaces/action/PickPlace
    pick_place/check_ready   service std_srvs/srv/Trigger
  Montrac (montrac_conveyor, conveyor_node), in /<conveyor_namespace>:
    envoyer_navette          service montrac_interfaces/srv/EnvoyerNavette
    cmd/liberer_navette      topic std_msgs/String
    navettes                 topic std_msgs/String (JSON state of the shuttles)
    ps22, ps21, ...          topics std_msgs/Bool (presence sensors of the posts)
    set_supervision          service std_srvs/srv/SetBool
    st1/set_release, ...     services std_srvs/srv/SetBool

The state machine (machine.py) runs in its own thread and calls the functions below; each one
blocks until its block answers, and returns as soon as safety_monitor() asks it to stop.
"""

import json
import math
import re
import signal
import threading
import time

from action_msgs.msg import GoalStatus
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from mfja_yaskawa_interfaces.action import PickPlace
from montrac_conveyor.devices import POST_SENSORS, STATIONS, STOPS
from montrac_interfaces.srv import EnvoyerNavette
from pge_orchestrator.machine import (
    ACTIVE_STATES, check_parameters, CycleParameters, State, StateMachine,
)
from pge_orchestrator_interfaces.msg import CycleState
from pge_orchestrator_interfaces.srv import StartCycle

NAV_ID = re.compile(r'^NAV_([1-9][0-9]*)$')
# Time given to the threads of the machine to stop (a running pick and place cancels its motion).
CLOSE_TIMEOUT_S = 30.0


class StartBox:
    """Hands a START from the service to wait_start() and its answer back to the service."""

    def __init__(self):
        self._cond = threading.Condition()
        self._request = None
        self._answer = None

    def submit(self, request, timeout):
        with self._cond:
            if self._request is not None:
                return False, 'Another START is being handled.'
            self._request = request
            self._answer = None
            self._cond.notify_all()
            if not self._cond.wait_for(lambda: self._answer is not None, timeout):
                self._request = None
                return False, 'The orchestrator did not take the START.'
            answer, self._answer = self._answer, None
            return answer

    def take(self, shutdown):
        with self._cond:
            while self._request is None:
                if shutdown.is_set():
                    return None
                self._cond.wait(0.2)
            request, self._request = self._request, None
            return request

    def answer(self, accepted, message):
        with self._cond:
            self._answer = (accepted, message)
            self._cond.notify_all()


class Orchestrator(Node):

    def __init__(self, **kwargs):
        super().__init__('orchestrator', **kwargs)
        arm = self.declare_parameter('arm_namespace', 'yaskawa_RIGHT').value
        conveyor = self.declare_parameter('conveyor_namespace', 'conveyor').value
        self.table_spots = list(self.declare_parameter('table_spots', ['YR1', 'YR2', 'YR3']).value)
        self.stations = list(self.declare_parameter('stations', ['MR1', 'MR2']).value)
        self.max_shuttle = self.declare_parameter('max_shuttle', 3).value
        self.expected_shuttles = self.declare_parameter('expected_shuttles', 1).value
        timeouts = {
            state: self.declare_parameter(f'timeout_s.{state.value.lower()}', default).value
            for state, default in zip(ACTIVE_STATES, (60.0, 120.0, 600.0, 240.0, 600.0))}
        self.trip_timeout_s = self.declare_parameter('shuttle_trip_timeout_s', 90.0).value
        self.leave_timeout_s = self.declare_parameter('shuttle_leave_timeout_s', 20.0).value
        self.service_wait_s = self.declare_parameter('service_wait_s', 5.0).value
        self.check_ready_timeout_s = self.declare_parameter('check_ready_timeout_s', 50.0).value
        self.cancel_wait_s = self.declare_parameter('cancel_wait_s', 20.0).value
        self.conveyor_fresh_s = self.declare_parameter('conveyor_fresh_s', 2.0).value
        monitor_period_s = self.declare_parameter('monitor_period_s', 0.1).value
        state_period_s = self.declare_parameter('state_period_s', 1.0).value

        unknown = [s for s in self.stations if s not in STATIONS]
        if unknown:
            raise ValueError(f'stations {unknown}: not stations of the Montrac '
                             f'({", ".join(STATIONS)}).')

        self.params = CycleParameters()
        self.machine = StateMachine(self, self.params, timeouts, publish=self._publish_status,
                                    monitor_period_s=monitor_period_s)
        self._start = StartBox()
        self._reset = threading.Event()
        self._safe_stop_done = False
        self._error_cause = None
        self._goal = None
        self._goal_lock = threading.Lock()
        self._last_state = None
        self._last_message = None
        group = ReentrantCallbackGroup()

        # HMI side.
        # Transient local: a new HMI gets the last states at once. Depth 10, not 1: DONE and IDLE
        # are published within a millisecond, and with a depth of 1 a subscriber could miss DONE.
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._state_pub = self.create_publisher(CycleState, 'state', latched)
        self._status_lock = threading.Lock()
        self.create_service(StartCycle, 'start', self._on_start, callback_group=group)
        self.create_service(Trigger, 'stop', self._on_stop, callback_group=group)
        self.create_service(Trigger, 'reset', self._on_reset, callback_group=group)
        self.create_timer(state_period_s, self._publish_status, callback_group=group)

        # Yaskawa.
        self.pick_place_client = ActionClient(self, PickPlace, f'/{arm}/pick_place',
                                              callback_group=group)
        self.check_ready_client = self.create_client(
            Trigger, f'/{arm}/pick_place/check_ready', callback_group=group)

        # Montrac.
        self.envoyer_client = self.create_client(
            EnvoyerNavette, f'/{conveyor}/envoyer_navette', callback_group=group)
        self.supervision_client = self.create_client(
            SetBool, f'/{conveyor}/set_supervision', callback_group=group)
        self.stop_clients = {
            name: self.create_client(SetBool, f'/{conveyor}/{name.lower()}/set_release',
                                     callback_group=group)
            for name in STOPS}
        self.liberer_pub = self.create_publisher(String, f'/{conveyor}/cmd/liberer_navette', 10)
        self._navettes = {}
        self._navettes_time = -math.inf
        self._sensor_time = -math.inf
        self._sensors = {}
        self.create_subscription(String, f'/{conveyor}/navettes', self._on_navettes, 10,
                                 callback_group=group)
        for station in self.stations:
            sensor = POST_SENSORS[STATIONS[station]]
            self.create_subscription(
                Bool, f'/{conveyor}/{sensor.lower()}',
                lambda msg, name=sensor: self._on_sensor(name, msg), 10, callback_group=group)

        self.get_logger().info(
            f'Orchestrator ready: Yaskawa /{arm}, Montrac /{conveyor}, table spots '
            f'{", ".join(self.table_spots)}, stations {", ".join(self.stations)}.')

    # ================================================================== functions of the states
    def wait_start(self):
        """IDLE: true when the operator starts a cycle with valid parameters."""
        request = self._start.take(self.machine.shutdown_requested)
        if request is None:
            return False
        reason = check_parameters(request, self.table_spots, self.stations, self.max_shuttle)
        if reason:
            message = f'START refused: {reason}'
            self._start.answer(False, message)
            self.machine.inform(message)
            return False
        self.params.set(request)
        shuttle = f'NAV_{request.shuttle}' if request.shuttle else 'the closest free shuttle'
        message = (f'Cycle started: {request.source} -> {request.station} with {shuttle} '
                   f'-> {request.destination}.')
        self._start.answer(True, message)
        self.machine.inform(message)
        return True

    def verify(self):
        """VERIFYING: true when the arm and the conveyor are ready."""
        response, reason = self._call(self.check_ready_client, Trigger.Request(),
                                      self.check_ready_timeout_s)
        if response is None:
            return self._fail(f'Yaskawa: {reason}')
        if not response.success:
            return self._fail(f'Yaskawa not ready: {response.message}')
        if not self.envoyer_client.service_is_ready():
            return self._fail('Montrac: service envoyer_navette not available '
                              '(is conveyor_node running?).')
        # Right after a launch the first states may still be on their way: wait for them a little.
        self._wait(lambda: self._conveyor_age() <= self.conveyor_fresh_s, self.conveyor_fresh_s)
        now = time.monotonic()
        if now - self._sensor_time > self.conveyor_fresh_s:
            return self._fail('Montrac: no sensor state from the conveyor (PLC or Gazebo not '
                              'connected?).')
        if now - self._navettes_time > self.conveyor_fresh_s:
            return self._fail('Montrac: no shuttle state on navettes.')
        detected = sorted(self._navettes)
        if not detected:
            return self._fail('Montrac: no shuttle detected on the conveyor.')
        if self.expected_shuttles > 0 and len(detected) != self.expected_shuttles:
            return self._fail(
                f'Montrac: the supervision tracks {len(detected)} shuttle(s) '
                f'({", ".join(detected)}) but {self.expected_shuttles} should be on the conveyor '
                '(expected_shuttles): one is counted twice or is missing. When the shuttles stand '
                'still: ros2 service call /conveyor/reset_tracking std_srvs/srv/Trigger')
        if self.params.shuttle and f'NAV_{self.params.shuttle}' not in self._navettes:
            return self._fail(f'Montrac: NAV_{self.params.shuttle} not detected '
                              f'(detected: {", ".join(detected)}).')
        self.machine.inform(f'Yaskawa ready; Montrac ready, shuttles {", ".join(detected)}.')
        return True

    def call_shuttle(self, shuttle, station):
        """CALLING_SHUTTLE: true when the shuttle stands at the station (post sensor)."""
        ok, used = self._send_shuttle(f'NAV_{shuttle}' if shuttle > 0 else '', station)
        if ok and shuttle <= 0:
            match = NAV_ID.match(used)
            if not match:
                return self._fail(f'call_shuttle: the supervision used {used!r}, not NAV_<n>.')
            self.params.shuttle = int(match.group(1))
        return ok

    def pick_place(self, pick_station, place_station):
        """LOADING, UNLOADING: true when the arm has moved the cube and is back home."""
        text = f'pick_place({pick_station}, {place_station})'
        if not self._wait(self.pick_place_client.server_is_ready, self.service_wait_s):
            return self._fail(f'{text}: action not available (is pick_place_server running?).')
        sent = self.pick_place_client.send_goal_async(
            PickPlace.Goal(pick_station=pick_station, place_station=place_station),
            feedback_callback=self._on_pick_place_feedback)
        # Waited even after a stop request: an accepted goal must be cancelled.
        if not self._wait(sent.done, self.service_wait_s, interruptible=False):
            return self._fail(f'{text}: no answer to the goal.')
        handle = sent.result()
        if not handle.accepted:
            return self._fail(f'{text}: goal refused by the arm (another goal running?).')
        finished = handle.get_result_async()
        with self._goal_lock:
            self._goal = (handle, finished)
        try:
            if not self._wait(finished.done, math.inf):
                self._cancel_goal()
                return False
            result = finished.result()
        finally:
            with self._goal_lock:
                self._goal = None
        self.machine.inform(f'{text}: {result.result.message}')
        return result.status == GoalStatus.STATUS_SUCCEEDED and result.result.success

    def circulate_shuttle(self, shuttle, stations):
        """CIRCULATING: true when the shuttle has gone through the stations and stands at the last.

        For each station: a shuttle already there is released first (it leaves the post for the
        central loop), then sent back, which makes the full loop of the list [station].
        """
        if shuttle <= 0:
            return self._fail('circulate_shuttle: no shuttle number (call_shuttle gave none).')
        nav = f'NAV_{shuttle}'
        for station in stations:
            section = STATIONS.get(station)
            if section is None:
                return self._fail(f'circulate_shuttle: unknown station {station}.')
            if self._section_of(nav) == section:
                # Called back only once it has left, on both sides: the post sensor is off (the
                # shuttle really left) and the supervision places it in the next section. Called
                # back while still tracked at the post, the supervision takes it as arrived and
                # counts it as a new shuttle at its next sensor.
                sensor = POST_SENSORS[section]

                def has_left(sensor=sensor, section=section):
                    return self._sensors.get(sensor) is False and self._section_of(nav) != section

                self.liberer_pub.publish(String(data=nav))
                self.machine.inform(f'{nav} released at {station}: it leaves the post.')
                if not self._wait(has_left, self.leave_timeout_s):
                    if self.machine.stop_requested.is_set():
                        return False
                    where = 'on the post' if self._sensors.get(sensor) else 'off the post'
                    return self._fail(
                        f'{nav} released at {station} but not seen leaving after '
                        f'{self.leave_timeout_s:.0f} s: sensor {sensor} {where}; '
                        f'supervision: {self._decision(nav)}.')
            ok, _ = self._send_shuttle(nav, station)
            if not ok:
                return False
        return True

    def report_done(self):
        """DONE: the end of the cycle for the HMI."""
        self.machine.inform(f'Cycle done: the cube is on {self.params.destination}, the arm is '
                            f'home, NAV_{self.params.shuttle} at {self.params.station}.')
        return True

    def handle_error(self, code):
        """ERROR: safe stop, cause for the HMI, then true once the operator pressed RESET.

        Order: the arm (a goal still running is cancelled: the motion stops at once and
        arm_controller holds the arm), the conveyor (supervision to tracking only, every stop
        closed: each shuttle halts at its next stop), the cause on the HMI, then RESET.
        """
        self._reset.clear()
        if self._error_cause is None:
            self._error_cause = self.machine.message
        where = self.machine.error_state
        self.get_logger().error(f'{code} in {where}: {self._error_cause}')
        self._cancel_goal()
        problems = []
        response, reason = self._call(self.supervision_client, SetBool.Request(data=False),
                                      self.service_wait_s, interruptible=False)
        if response is None or not response.success:
            problems.append(f'set_supervision false: {reason or response.message}')
        else:
            for name, client in self.stop_clients.items():
                response, reason = self._call(client, SetBool.Request(data=False),
                                              self.service_wait_s, interruptible=False)
                if response is None or not response.success:
                    problems.append(f'{name}: {reason or response.message}')
        if problems:
            self._safe_stop_done = False
            self.machine.inform(
                f'{code} in {where}: {self._error_cause} Safe stop of the conveyor incomplete '
                f'({"; ".join(problems)}): retrying; use the emergency stop if a shuttle moves.')
            return False
        self._safe_stop_done = True
        self.machine.inform(f'{code} in {where}: {self._error_cause} Cell stopped (arm held, '
                            'conveyor stops closed). Press RESET when the cell is clear.')
        if not self._wait(self._reset.is_set, math.inf, interruptible=False):
            return False
        response, reason = self._call(self.supervision_client, SetBool.Request(data=True),
                                      self.service_wait_s, interruptible=False)
        if response is None or not response.success:
            self.machine.inform(f'RESET: the conveyor supervision did not restart '
                                f'({reason or response.message}); press RESET again.')
            return False
        self._safe_stop_done = False
        self._error_cause = None
        self.machine.inform('RESET done: the supervision drives the conveyor again. Waiting for '
                            'START.')
        return True

    # ================================================================== helpers
    def _fail(self, message):
        self.machine.inform(message)
        return False

    def _wait(self, condition, timeout, interruptible=True):
        """Wait until condition(); false on timeout, on a stop request (if interruptible) or at
        shutdown."""
        end = time.monotonic() + timeout
        while not condition():
            if self.machine.shutdown_requested.is_set():
                return False
            if interruptible and self.machine.stop_requested.is_set():
                return False
            if time.monotonic() > end:
                return False
            time.sleep(0.05)
        return True

    def _call(self, client, request, timeout, interruptible=True):
        """(response, '') or (None, reason) for one service call."""
        if not self._wait(client.service_is_ready, self.service_wait_s, interruptible):
            return None, f'service {client.srv_name} not available.'
        future = client.call_async(request)
        if not self._wait(future.done, timeout, interruptible):
            return None, (f'no answer from {client.srv_name} within {timeout:.0f} s.'
                          if not self.machine.stop_requested.is_set() else 'interrupted.')
        return future.result(), ''

    def _send_shuttle(self, nav_id, station):
        """envoyer_navette: (success, shuttle used)."""
        text = f'envoyer_navette({nav_id or "closest free"}, {station})'
        request = EnvoyerNavette.Request(nav_id=nav_id, cible=station,
                                         timeout_s=float(self.trip_timeout_s))
        response, reason = self._call(self.envoyer_client, request, self.trip_timeout_s + 10.0)
        if response is None:
            if not self.machine.stop_requested.is_set():
                self.machine.inform(f'{text}: {reason}')
            return False, ''
        message = f'{text}: {response.message}'
        if not response.success:
            message += f'; supervision: {self._decision(response.nav_id_utilise or nav_id)}'
        self.machine.inform(message)
        return response.success, response.nav_id_utilise

    def _cancel_goal(self):
        """Cancel the pick and place goal in progress and wait until the arm has stopped."""
        with self._goal_lock:
            goal = self._goal
        if goal is None:
            return
        handle, finished = goal
        self.get_logger().warning('Cancelling the pick and place in progress.')
        handle.cancel_goal_async()
        if self._wait(finished.done, self.cancel_wait_s, interruptible=False):
            self.machine.inform(f'Arm: {finished.result().result.message}')
        else:
            self.machine.inform(f'Arm: no end of the goal within {self.cancel_wait_s:.0f} s '
                                'after the cancel request.')

    def _conveyor_age(self):
        return time.monotonic() - min(self._sensor_time, self._navettes_time)

    def _decision(self, nav):
        """What the supervision says about a shuttle, and the shuttles it tracks (diagnosis)."""
        entry = self._navettes.get(nav)
        state = (f'{nav} on {entry.get("troncon")}, {entry.get("decision")}' if entry
                 else f'{nav} not tracked')
        return f'{state} (tracked: {", ".join(sorted(self._navettes)) or "none"})'

    def _section_of(self, nav):
        entry = self._navettes.get(nav)
        return entry.get('troncon') if entry else None

    # ================================================================== subscriptions
    def _on_navettes(self, msg):
        try:
            data = json.loads(msg.data)
            self._navettes = {n['nav_id']: n for n in data.get('navettes', [])}
            self._navettes_time = time.monotonic()
        except (ValueError, KeyError, TypeError) as error:
            self.get_logger().warning(f'navettes: unreadable message ({error}).',
                                      throttle_duration_sec=10.0)

    def _on_sensor(self, name, msg):
        self._sensors[name] = bool(msg.data)
        self._sensor_time = time.monotonic()

    def _on_pick_place_feedback(self, msg):
        feedback = msg.feedback
        where = f' at {feedback.place}' if feedback.place else ''
        self.machine.inform(f'Arm: {feedback.stage}{where}.')

    # ================================================================== HMI services and state
    def _on_start(self, request, response):
        if self.machine.state != State.IDLE:
            response.success = False
            response.message = ('START refused: a cycle is running '
                                f'(state {self.machine.state.value}).')
            return response
        params = CycleParameters(shuttle=request.shuttle, source=request.source.strip(),
                                 station=request.station.strip(),
                                 destination=request.destination.strip())
        response.success, response.message = self._start.submit(params, 5.0)
        return response

    def _on_stop(self, request, response):
        response.success, response.message = self.machine.request_abort()
        if response.success:
            self.get_logger().warning(response.message)
        return response

    def _on_reset(self, request, response):
        if self.machine.state != State.ERROR:
            response.success = False
            response.message = f'RESET refused: not in ERROR (state {self.machine.state.value}).'
        elif not self._safe_stop_done:
            response.success = False
            response.message = 'RESET refused: the safe stop is not complete yet.'
        else:
            self._reset.set()
            response.success = True
            response.message = 'RESET accepted.'
        return response

    def _publish_status(self, _status=None):
        # The state is read here, under the lock, not taken from the caller: the machine thread,
        # the feedback callbacks and the timer all publish, and a state read before the lock
        # could be published after a newer one (an HMI would see the state go back).
        with self._status_lock:
            status = self.machine.status()
            msg = CycleState(
                stamp=self.get_clock().now().to_msg(), state=status['state'],
                function=status['function'], shuttle=int(status['shuttle']),
                source=status['source'], station=status['station'],
                destination=status['destination'], error_code=status['error_code'],
                error_state=status['error_state'], message=status['message'])
            self._state_pub.publish(msg)
            # Log what changed: the state or its function, then the message.
            step = (status['state'], status['function'])
            if step != self._last_state:
                self._last_state = step
                self.get_logger().info(f'[{status["state"]}] {status["function"]}'.rstrip())
            if status['message'] != self._last_message:
                self._last_message = status['message']
                self.get_logger().info(f'    {status["message"]}')


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main(args=None):
    # Ctrl+C, and the SIGTERM that ros2 launch sends after it, are handled here, so that a running
    # pick and place can still cancel its motion through ROS before the node stops.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node = Orchestrator()
    # Single-threaded: every callback is short (the state machine and the safety monitor run in
    # threads of their own, and START only waits for the machine to take it). A
    # MultiThreadedExecutor stalled the whole process for seconds at a time (arm feedback up to
    # 7 s late, the safety monitor's view of the cell with it), measured with stall_probe on
    # 10/12/2026; on a SingleThreadedExecutor the delays stayed below 10 ms.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threads = [threading.Thread(target=node.machine.run, name='state_machine', daemon=True),
               threading.Thread(target=node.machine.safety_monitor, name='safety_monitor',
                                daemon=True)]
    for thread in threads:
        thread.start()
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.2)
    except KeyboardInterrupt:
        node.get_logger().info('Stopping the orchestrator.')
        node.machine.shutdown()
        end = time.monotonic() + CLOSE_TIMEOUT_S
        while any(t.is_alive() for t in threads) and time.monotonic() < end:
            executor.spin_once(timeout_sec=0.1)
    finally:
        node.machine.shutdown()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
