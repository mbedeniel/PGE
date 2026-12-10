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

"""ROS 2 interfaces of the Montrac, above ros2_control: the same with the real PLC and in Gazebo.

Run in the namespace of the conveyor (/conveyor). Two levels:

Devices (team document "Interfaces ROS 2 du convoyeur a navettes"):
  ps1 ... ps24, cp1 ... cp10, cpi1 ... cpi8   std_msgs/Bool   presence sensors
  a1/right, a1/left, ... a12/left              std_msgs/Bool   switch position feedback
  a1/set_direction ... a12/set_direction       std_srvs/SetBool  true right, false left
  st1/set_release ... st24/set_release         std_srvs/SetBool  true let pass, false stop
  pi1/set_engage ... pi8/set_engage            std_srvs/SetBool  indexers (not in the document)

Shuttles (team supervision, montrac_logique.py, same API as their montrac_ros_node.py):
  envoyer_navette        montrac_interfaces/EnvoyerNavette  send a shuttle to a section, wait;
                                           cible also accepts the stations MR1 (post P1) and MR2
                                           (post P2); for a post, success once the shuttle stands
                                           at it (presence sensor of the post), not only when it
                                           enters the section;
                                           timeout_s 0: call_timeout_s (120 s; the team's node:
                                           30 s, less than two loops of the real conveyor)
  cmd/appel_navette      std_msgs/String  "T3_P3" or {"cible": "T3_P3", "nav_id": "NAV_1"}
  cmd/liberer_navette    std_msgs/String  "NAV_1": the shuttle goes back to the central loop
  troncons, navettes     std_msgs/String  JSON state of the sections and of the shuttles
  set_supervision        std_srvs/SetBool  true: the supervision drives the conveyor (default);
                                           false: it only tracks the shuttles (not in the document)
  reset_tracking         std_srvs/Trigger  forget the tracked shuttles; they are found again on the
                                           sensors they stand on (not in the document)

While the supervision drives the conveyor, it rewrites the stops, indexers and switches every
80 ms: the device services then refuse, instead of being overwritten without notice. Call
set_supervision false to drive the devices by hand.

Both levels write through one object (GpioPlc), which alone publishes on
gpio_controller/commands: the controller keeps only the last message, so two publishers would
cancel each other's commands.

The supervision follows each shuttle by the sensors it passes. It must see every sensor change:
the GPIO states are therefore subscribed with a deep queue (states_queue_depth, 10 s at 20 Hz),
and GpioPlc hands the changes to the supervision in order (see gpio_plc.py), so that a pause of
the computer does not make it miss a shuttle and count it twice.

Each change of the supervision's view of a shuttle (section, sensor, target, decision) is logged
(log_decisions, see shuttle_log.py): the log alone tells why a call failed.

A switch keeps its position while a shuttle may be on it (switch_clear_s after a shuttle passed
one of its stops open, see gpio_plc.py): a request for it, from the supervision or by hand, is
applied once it is clear, and the log says so.

Sensors known to be broken can be listed (faulty_sensors, for instance "PS22,CPI8"; empty by
default): a section passed unseen is then replaced by the layout of the conveyor
(faulty_sensors.py), and each replacement is logged.
"""

import json
import time

from control_msgs.msg import DynamicInterfaceGroupValues
from control_msgs.msg import InterfaceValue
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from std_msgs.msg import String
from std_srvs.srv import SetBool
from std_srvs.srv import Trigger

from montrac_conveyor import devices
from montrac_conveyor import faulty_sensors
from montrac_conveyor import shuttle_log
from montrac_conveyor.gpio_plc import as_bit
from montrac_conveyor.gpio_plc import GpioPlc
from montrac_conveyor.montrac_logique import SupervisionMontrac
from montrac_conveyor.montrac_logique import TRONCONS
from montrac_interfaces.srv import EnvoyerNavette


class ConveyorNode(Node):

    def __init__(self):
        super().__init__('conveyor')
        controller = self.declare_parameter('controller', 'gpio_controller').value
        supervision = self.declare_parameter('supervision', True).value
        state_period = self.declare_parameter('state_period', 0.1).value
        republish_period = self.declare_parameter('republish_period', 0.5).value
        link_timeout = self.declare_parameter('link_timeout', 1.0).value
        # GPIO state messages kept while the node is busy: 200 = 10 s at 20 Hz (see the header).
        states_queue_depth = self.declare_parameter('states_queue_depth', 200).value
        # Time a switch keeps its position after a shuttle could pass one of its stops open.
        switch_clear_s = self.declare_parameter('switch_clear_s', 4.0).value
        # Wait of envoyer_navette when the request gives none (timeout_s 0). A call can need two
        # loops of the central loop (one more when the shuttle just passed the switch), about
        # 25 s each on the real conveyor.
        self._call_timeout_s = self.declare_parameter('call_timeout_s', 120.0).value
        self._log_decisions = self.declare_parameter('log_decisions', True).value
        # Sensors that do not work, "PS22,CPI8" (faulty_sensors.py); empty: none.
        faulty = faulty_sensors.parse(self.declare_parameter('faulty_sensors', '').value)
        self._group = ReentrantCallbackGroup()
        # The state timer never runs twice at once (it keeps what it last logged).
        self._timer_group = MutuallyExclusiveCallbackGroup()

        self._commands = self.create_publisher(
            DynamicInterfaceGroupValues, f'{controller}/commands', 10)
        self.plc = GpioPlc(self._publish_commands, time.monotonic, link_timeout,
                           switch_clear_s=switch_clear_s, faulty_sensors=faulty)
        for rule in self.plc.substitution.rules:
            self.get_logger().warning(f'Faulty sensors: {rule.describe()}')
        if self.plc.substitution.uncovered:
            self.get_logger().warning(
                f'Listed as faulty but not replaced: {", ".join(self.plc.substitution.uncovered)} '
                '(their section has a working sensor, or no single way after it).')
        self.create_subscription(
            DynamicInterfaceGroupValues, f'{controller}/gpio_states', self._on_states,
            states_queue_depth, callback_group=self._group)

        # Device level.
        self._sensor_pubs = {
            name: self.create_publisher(Bool, devices.sensor_topic(name), 10)
            for name in devices.SENSORS}
        self._feedback_pubs = {
            (switch, side): self.create_publisher(Bool, devices.feedback_topic(switch, side), 10)
            for switch in devices.SWITCHES for side in (devices.RIGHT, devices.LEFT)}
        for switch in devices.SWITCHES:
            self.create_service(
                SetBool, f'{switch.lower()}/set_direction',
                lambda request, response, s=switch: self._set_direction(s, request, response),
                callback_group=self._group)
        for name in devices.STOPS:
            self.create_service(
                SetBool, f'{name.lower()}/set_release',
                lambda request, response, n=name: self._set_output(n, request, response),
                callback_group=self._group)
        for name in devices.INDEXERS:
            self.create_service(
                SetBool, f'{name.lower()}/set_engage',
                lambda request, response, n=name: self._set_output(n, request, response),
                callback_group=self._group)

        # Shuttle level: the team supervision, on the conveyor seen through ros2_control.
        self.supervision = SupervisionMontrac(self.plc)
        self.supervision.pilotage_actif = bool(supervision)
        self.supervision.demarrer()
        self.create_service(SetBool, 'set_supervision', self._set_supervision,
                            callback_group=self._group)
        self.create_service(Trigger, 'reset_tracking', self._reset_tracking,
                            callback_group=self._group)
        self._troncons = self.create_publisher(String, 'troncons', 10)
        self._navettes = self.create_publisher(String, 'navettes', 10)
        self.create_subscription(String, 'cmd/appel_navette', self._on_appel, 10,
                                 callback_group=self._group)
        self.create_subscription(String, 'cmd/liberer_navette', self._on_liberer, 10,
                                 callback_group=self._group)
        self.create_service(EnvoyerNavette, 'envoyer_navette', self._envoyer_navette,
                            callback_group=self._group)

        self.create_timer(state_period, self._publish_states, callback_group=self._timer_group)
        # The controller keeps the last message; sending it again serves a controller restarted.
        self.create_timer(republish_period, self.plc.republish, callback_group=self._group)
        self._was_connected = None
        self._dropped = 0
        self._logged = {}
        self.get_logger().info(
            f'Conveyor interfaces on {self.get_namespace()}, controller {controller}, '
            f'supervision {"driving" if supervision else "tracking only"}.')

    # --- ros2_control side ---------------------------------------------------------------------

    def _on_states(self, msg):
        self.plc.on_states(
            msg.interface_groups,
            [v.interface_names for v in msg.interface_values],
            [v.values for v in msg.interface_values])

    def _publish_commands(self, groups, names, values):
        msg = DynamicInterfaceGroupValues()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.interface_groups = list(groups)
        msg.interface_values = [
            InterfaceValue(interface_names=list(n), values=list(v)) for n, v in zip(names, values)]
        self._commands.publish(msg)

    # --- device level ---------------------------------------------------------------------------

    def _publish_states(self):
        connected = self.plc.connected
        if connected != self._was_connected:
            self._was_connected = connected
            if connected:
                self.get_logger().info('Conveyor states received.')
            else:
                self.get_logger().warning(
                    'No conveyor state, or PLC not connected: device topics paused.')
        dropped = self.plc.sensor_changes_dropped
        if dropped != self._dropped:
            self._dropped = dropped
            behind = self.plc.pending_sensor_changes()
            self.get_logger().error(
                f'The supervision fell more than {behind} sensor changes behind and some were '
                'dropped: the shuttle tracking may be wrong (reset_tracking once the shuttles '
                'stand still).')
        for event in self.plc.take_events():
            self.get_logger().info(event)
        if connected:
            for name, pub in self._sensor_pubs.items():
                pub.publish(Bool(data=as_bit(self.plc.state(devices.sensor_interface(name))) == 1))
            for (switch, side), pub in self._feedback_pubs.items():
                pub.publish(Bool(data=as_bit(self.plc.state(f'{switch}/{side}')) == 1))
        self._publish_shuttles()

    def _refuse(self, response):
        if self.supervision.pilotage_actif:
            response.success = False
            response.message = ('The shuttle supervision drives the conveyor: call '
                                'set_supervision with false first.')
            return True
        if not self.plc.connected:
            response.success = False
            response.message = 'Conveyor not connected.'
            return True
        return False

    def _set_direction(self, switch, request, response):
        if self._refuse(response):
            return response
        applied = self.plc.set_command(
            devices.direction_interface(switch), 1.0 if request.data else 0.0)
        response.success = True
        response.message = (f'{switch}: {"right" if request.data else "left"} requested; the '
                            f'position topics confirm the end of the rotation.')
        if not applied:
            response.message += ' A shuttle may be on it: held until it is clear.'
        return response

    def _set_output(self, name, request, response):
        if self._refuse(response):
            return response
        self.plc.set_command(devices.output_interface(name), 1.0 if request.data else 0.0)
        response.success = True
        response.message = f'{name}: {1 if request.data else 0} requested.'
        return response

    def _set_supervision(self, request, response):
        self.supervision.pilotage_actif = bool(request.data)
        response.success = True
        response.message = ('Supervision drives the conveyor.' if request.data else
                            'Supervision only tracks the shuttles; devices driven by hand.')
        self.get_logger().info(response.message)
        return response

    def _reset_tracking(self, request, response):
        before = sorted(self.supervision.get_snapshot_etat()['navettes'])
        self.supervision.reset_navettes()
        response.success = True
        response.message = (f'Tracking reset (was: {", ".join(before) or "no shuttle"}); the '
                            'shuttles are found again on the sensors they stand on.')
        self.get_logger().info(response.message)
        return response

    # --- shuttle level (as in montrac_ros_node.py of the team repository) -----------------------

    def _publish_shuttles(self):
        snap = self.supervision.get_snapshot_etat()
        navettes = snap['navettes']
        occupation = {tr: None for tr in TRONCONS}
        for nav_id, nav in navettes.items():
            occupation[nav.troncon] = nav_id
        self._troncons.publish(String(data=json.dumps(
            {'troncons': TRONCONS, 'occupation': occupation})))
        etat = [
            {'nav_id': nav.nav_id, 'troncon': nav.troncon, 'capteur': nav.capteur,
             'cible': nav.cible, 'arrivee': nav.en_attente_livraison,
             'decision': nav.decision_txt}
            for nav in navettes.values()]
        self._navettes.publish(String(data=json.dumps({'count': len(etat), 'navettes': etat})))
        if self._log_decisions:
            self._logged, lines = shuttle_log.changes(self._logged, etat)
            for line in lines:
                self.get_logger().info(line)

    def _on_appel(self, msg):
        contenu = msg.data.strip()
        nav_id = None
        cible = contenu
        if contenu.startswith('{'):
            try:
                payload = json.loads(contenu)
            except json.JSONDecodeError:
                self.get_logger().error(f'Invalid JSON: {contenu}')
                return
            cible = payload.get('cible', '')
            nav_id = payload.get('nav_id')
        _, _, info = self.supervision.appeler_navette(cible=cible, nav_id=nav_id)
        self.get_logger().info(f'[appel_navette] {info}')

    def _on_liberer(self, msg):
        _, info = self.supervision.liberer_navette(msg.data.strip())
        self.get_logger().info(f'[liberer_navette] {info}')

    def _envoyer_navette(self, request, response):
        cible = devices.STATIONS.get(request.cible.strip(), request.cible.strip())
        # The supervision reports the arrival when the shuttle enters the section of the target;
        # for a post, that can be before the post (CP9 for T2_P2). A robot needs the shuttle at
        # the post: wait for its presence sensor as well.
        post_sensor = devices.POST_SENSORS.get(cible)
        nav_demande = request.nav_id.strip() if request.nav_id else None
        timeout_s = float(request.timeout_s) if request.timeout_s > 0.0 else self._call_timeout_s

        ok, nav_id, info = self.supervision.appeler_navette(cible=cible, nav_id=nav_demande)
        response.nav_id_utilise = nav_id
        if not ok:
            response.success = False
            response.message = info
            return response

        debut = time.monotonic()
        while time.monotonic() - debut < timeout_s and rclpy.ok():
            nav = self.supervision.get_snapshot_etat()['navettes'].get(nav_id)
            if nav is None:
                response.success = False
                response.message = f'{nav_id} retiree pendant le trajet'
                return response
            if nav.cible != cible:
                response.success = False
                response.message = f'Trajet interrompu : nouvelle cible {nav.cible}'
                return response
            at_post = post_sensor is None or \
                as_bit(self.plc.state(devices.sensor_interface(post_sensor))) == 1
            if nav.troncon == cible and nav.en_attente_livraison and at_post:
                response.success = True
                response.message = f'{nav_id} arrivee sur {cible} (capteur {nav.capteur})'
                return response
            time.sleep(0.1)
        response.success = False
        response.message = f'Timeout ({timeout_s}s) : {nav_id} n\'a pas atteint {cible}'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = ConveyorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.supervision.arreter()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
