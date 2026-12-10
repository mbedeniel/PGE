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

"""Fake Yaskawa and Montrac with the ROS interfaces the orchestrator uses, without hardware.

    ros2 run pge_orchestrator fake_cell
    ros2 launch pge_orchestrator orchestrator.launch.py fake_cell:=true

For the HMI and the tests: the orchestrator runs against it exactly as against the real blocks.

  /yaskawa_RIGHT/pick_place               action PickPlace: one stage every stage_s seconds,
                                          feedback per stage, cancel stops it
  /yaskawa_RIGHT/pick_place/check_ready   service Trigger: parameter arm_ready
  /conveyor/envoyer_navette               service EnvoyerNavette: the shuttle reaches its target
                                          trip_s seconds after the call, while the supervision
                                          drives
  /conveyor/cmd/liberer_navette           topic String: the shuttle leaves its post after leave_s
                                          (post sensor off), and the tracking places it in the
                                          next section next_sensor_s later; called back before,
                                          the trip fails, as the real supervision would then
                                          count it twice
  /conveyor/navettes                      topic String: JSON state of the shuttles
  /conveyor/ps22, ps21, ps2, ps3          topics Bool: presence sensors of the posts P1 to P4
  /conveyor/set_supervision               service SetBool
  /conveyor/reset_tracking                service Trigger
  /conveyor/st1/set_release, ...          services SetBool, refused while the supervision drives

Errors to try, at any time: ros2 param set /fake_cell arm_ready false (NOT_READY),
fail_pick_place true (LOADING_FAILED or UNLOADING_FAILED), fail_shuttle true
(SHUTTLE_CALL_FAILED or TRANSPORT_FAILED), stage_s 1000.0 (TIMEOUT_LOADING).

No callback waits: a pick and place and a shuttle trip are coroutines that await a future, which
the timers complete (the arm's stages every 20 ms while a goal runs, the conveyor every 0.1 s).
The node therefore runs on a SingleThreadedExecutor, as the orchestrator does, and on any
executor without holding its threads for whole motions.
"""

import json
import signal
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from mfja_yaskawa_interfaces.action import PickPlace
from montrac_conveyor.devices import POST_SENSORS, STATIONS, STOPS
from montrac_interfaces.srv import EnvoyerNavette

# Stages of one goal, as pick_place_server reports them, and where each happens.
STAGES = (('gripper_start', ''), ('home', ''), ('approach', 'pick'), ('descend', 'pick'),
          ('grasp', 'pick'), ('lift', 'pick'), ('home', ''), ('approach', 'place'),
          ('lower', 'place'), ('release', 'place'), ('retract', 'place'), ('home', ''))
# Section a released shuttle goes to; the shuttles wait first at ST20, ST23 and ST4.
AFTER_RELEASE = {'T1_P1': 'T6_OUEST', 'T2_P2': 'T1_P1', 'T3_P3': 'T4_P4', 'T4_P4': 'T8_BAS_D'}
START_SECTIONS = ('T0_DROITE', 'T0_HAUT', 'T0_BAS')
# While a goal runs, the arm is looked at every ARM_POLL_S: end of a stage, cancel request.
ARM_POLL_S = 0.02


class Shuttle:

    def __init__(self, nav_id, section):
        self.nav_id = nav_id
        self.section = section
        self.target = None
        self.remaining = 0.0
        self.off_post = False  # released, off its post sensor, still tracked at the post

    def state(self):
        arrived = self.target is not None and self.section == self.target
        return {'nav_id': self.nav_id, 'troncon': self.section, 'capteur': '',
                'cible': self.target, 'arrivee': arrived,
                'decision': 'POSTE' if arrived else ('TRAJET' if self.target else 'LIBRE')}


class FakeCell(Node):

    def __init__(self, **kwargs):
        super().__init__('fake_cell', **kwargs)
        arm = self.declare_parameter('arm_namespace', 'yaskawa_RIGHT').value
        conveyor = self.declare_parameter('conveyor_namespace', 'conveyor').value
        count = self.declare_parameter('shuttles', 1).value
        self.declare_parameter('arm_ready', True)
        self.declare_parameter('fail_pick_place', False)
        self.declare_parameter('fail_shuttle', False)
        self.declare_parameter('stage_s', 0.2)
        self.declare_parameter('trip_s', 1.0)
        self.declare_parameter('leave_s', 0.5)
        self.declare_parameter('next_sensor_s', 0.5)
        self.places = list(self.declare_parameter(
            'places', ['YR1', 'YR2', 'YR3', 'MR1', 'MR2']).value)
        self.period = 0.1
        group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.supervision = True
        self.stops = {name: 0 for name in STOPS}
        self.shuttles = {f'NAV_{i}': Shuttle(f'NAV_{i}', START_SECTIONS[i - 1])
                         for i in range(1, max(1, min(3, count)) + 1)}
        self.busy = False
        self.group = group
        self.trips = []         # pending envoyer_navette: [nav, target, deadline, timeout, future]
        self.goal = None        # running pick and place (dict), driven by self._arm_timer
        self._arm_timer = None

        ActionServer(self, PickPlace, f'/{arm}/pick_place', execute_callback=self._pick_place,
                     goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=group)
        self.create_service(Trigger, f'/{arm}/pick_place/check_ready', self._check_ready,
                            callback_group=group)
        self.create_service(EnvoyerNavette, f'/{conveyor}/envoyer_navette', self._envoyer,
                            callback_group=group)
        self.create_service(SetBool, f'/{conveyor}/set_supervision', self._set_supervision,
                            callback_group=group)
        self.create_service(Trigger, f'/{conveyor}/reset_tracking', self._reset_tracking,
                            callback_group=group)
        for name in STOPS:
            self.create_service(
                SetBool, f'/{conveyor}/{name.lower()}/set_release',
                lambda request, response, n=name: self._set_release(n, request, response),
                callback_group=group)
        self.create_subscription(String, f'/{conveyor}/cmd/liberer_navette', self._liberer, 10,
                                 callback_group=group)
        self.navettes_pub = self.create_publisher(String, f'/{conveyor}/navettes', 10)
        self.sensor_pubs = {section: self.create_publisher(Bool, f'/{conveyor}/{sensor.lower()}',
                                                           10)
                            for section, sensor in POST_SENSORS.items()}
        self.create_timer(self.period, self._tick, callback_group=group)
        self.get_logger().info(
            f'Fake cell: /{arm}/pick_place and /{conveyor} with {len(self.shuttles)} shuttle(s).')

    def value(self, name):
        return self.get_parameter(name).value

    # ------------------------------------------------------------------ conveyor
    def _tick(self):
        with self.lock:
            for shuttle in self.shuttles.values():
                if self.supervision and shuttle.remaining > 0.0:
                    shuttle.remaining -= self.period
                    if shuttle.remaining > 0.0:
                        continue
                    lag = self.value('next_sensor_s')
                    if shuttle.target is None and not shuttle.off_post and lag > 0.0:
                        shuttle.off_post = True
                        shuttle.remaining = lag
                    else:
                        shuttle.section = shuttle.target or AFTER_RELEASE.get(
                            shuttle.section, 'T0_GAUCHE')
                        shuttle.off_post = False
            states = [s.state() for s in self.shuttles.values()]
            occupied = {s.section for s in self.shuttles.values() if not s.off_post}
            finished = self._finished_trips()
        self.navettes_pub.publish(String(data=json.dumps({'count': len(states),
                                                          'navettes': states})))
        for section, pub in self.sensor_pubs.items():
            pub.publish(Bool(data=section in occupied))
        for future, answer in finished:
            future.set_result(answer)

    def _finished_trips(self):
        """Trips that end now (lock held): [(future, (success, message))]."""
        finished = []
        now = time.monotonic()
        for trip in list(self.trips):
            nav, target, deadline, timeout, future = trip
            shuttle = self.shuttles[nav]
            if shuttle.target != target:
                answer = (False, f'Trajet interrompu : nouvelle cible {shuttle.target}')
            elif shuttle.section == target:
                answer = self._arrival(nav, target)
            elif now > deadline:
                answer = (False, f'Timeout ({timeout}s) : {nav} n\'a pas atteint {target}')
            else:
                continue
            self.trips.remove(trip)
            finished.append((future, answer))
        return finished

    def _arrival(self, nav, target):
        if self.value('fail_shuttle'):
            return False, 'simulated failure (fail_shuttle)'
        return True, f'{nav} arrivee sur {target}'

    async def _envoyer(self, request, response):
        target = STATIONS.get(request.cible.strip(), request.cible.strip())
        timeout = request.timeout_s if request.timeout_s > 0.0 else 30.0
        with self.lock:
            nav = request.nav_id.strip() or next(iter(self.shuttles))
            response.nav_id_utilise = nav
            shuttle = self.shuttles.get(nav)
            if shuttle is None:
                response.success = False
                response.message = f'{nav} introuvable'
                return response
            if shuttle.off_post and shuttle.section == target:
                response.success = False
                response.message = (f'{nav} called back while leaving {target}: the supervision '
                                    'still tracks it there (it would count it twice)')
                return response
            shuttle.target = target
            # A trip still pending for this shuttle ends now: its target changed.
            finished = self._finished_trips()
            arrived = None
            if shuttle.section == target:
                shuttle.remaining = 0.0
                response.success, response.message = self._arrival(nav, target)
            else:
                shuttle.remaining = self.value('trip_s')
                arrived = Future()
                self.trips.append([nav, target, time.monotonic() + timeout, timeout, arrived])
        for future, answer in finished:
            future.set_result(answer)
        if arrived is not None:
            response.success, response.message = await arrived
        return response

    def _liberer(self, msg):
        with self.lock:
            shuttle = self.shuttles.get(msg.data.strip())
            if shuttle is not None:
                shuttle.target = None
                shuttle.remaining = self.value('leave_s')

    def _set_supervision(self, request, response):
        with self.lock:
            self.supervision = bool(request.data)
        response.success = True
        response.message = 'Supervision drives the conveyor.' if request.data else \
            'Supervision only tracks the shuttles; devices driven by hand.'
        return response

    def _reset_tracking(self, request, response):
        response.success = True
        response.message = 'Tracking reset (fake cell: nothing to do).'
        return response

    def _set_release(self, name, request, response):
        with self.lock:
            if self.supervision:
                response.success = False
                response.message = ('The shuttle supervision drives the conveyor: call '
                                    'set_supervision with false first.')
                return response
            self.stops[name] = 1 if request.data else 0
        response.success = True
        response.message = f'{name}: {self.stops[name]} requested.'
        return response

    # ------------------------------------------------------------------ arm
    def _check_ready(self, request, response):
        response.success = bool(self.value('arm_ready'))
        response.message = 'ready (fake cell)' if response.success else \
            'MotoROS2 reports that motion is not possible (fake cell, arm_ready false).'
        return response

    def _on_goal(self, goal):
        return GoalResponse.REJECT if self.busy else GoalResponse.ACCEPT

    async def _pick_place(self, goal_handle):
        pick, place = goal_handle.request.pick_station, goal_handle.request.place_station
        result = PickPlace.Result()
        if pick not in self.places or place not in self.places or pick == place:
            goal_handle.abort()
            result.message = f'invalid places {pick} -> {place} (fake cell).'
            return result
        self.busy = True
        try:
            done = Future()
            with self.lock:
                self.goal = {'handle': goal_handle, 'pick': pick, 'place': place, 'stage': 0,
                             'end': time.monotonic() + self.value('stage_s'), 'done': done}
                if self._arm_timer is not None:
                    self.destroy_timer(self._arm_timer)
                self._arm_timer = self.create_timer(ARM_POLL_S, self._arm_step,
                                                    callback_group=self.group)
            if self.executor is not None:
                self.executor.wake()  # the new timer joins the wait set at once
            outcome = await done
            if outcome == 'canceled':
                goal_handle.canceled()
                result.message = 'cancelled: the motion in progress was stopped.'
            elif outcome == 'aborted':
                goal_handle.abort()
                result.message = 'simulated failure (fail_pick_place).'
            else:
                goal_handle.succeed()
                result.success = True
                result.message = f'cube taken at {pick} and put at {place}; the arm is home.'
            return result
        finally:
            self.busy = False

    def _arm_step(self):
        """Timer of a running goal: cancel request, end of the current stage."""
        with self.lock:
            goal = self.goal
            if goal is None:
                return
            handle = goal['handle']
            outcome = None
            feedback = None
            if handle.is_cancel_requested:
                outcome = 'canceled'
            elif time.monotonic() >= goal['end']:
                stage, where = STAGES[goal['stage']]
                if stage == 'release' and self.value('fail_pick_place'):
                    outcome = 'aborted'
                else:
                    feedback = PickPlace.Feedback(
                        stage=stage, place={'pick': goal['pick'],
                                            'place': goal['place']}.get(where, ''))
                    goal['stage'] += 1
                    goal['end'] = time.monotonic() + self.value('stage_s')
                    if goal['stage'] == len(STAGES):
                        outcome = 'succeeded'
            if outcome is not None:
                self.goal = None
                self._arm_timer.cancel()
        if feedback is not None:
            handle.publish_feedback(feedback)
        if outcome is not None:
            goal['done'].set_result(outcome)


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node = FakeCell()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
