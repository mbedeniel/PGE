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

"""The conveyor as the shuttle supervision sees it, on top of the ros2_control GPIO controller.

GpioPlc has the methods of automate_plc.AutomateConvoyeur (team Montrac repository) that the
supervision uses: connected, ip, getCapteur(), setActionneur(), setAiguillage(). Instead of Modbus
registers, it reads the GPIO states published by gpio_controllers/GpioCommandController and sends
it commands. The supervision therefore runs unchanged on the real PLC and in Gazebo.

No ROS import here: the node gives the functions that publish and tell the time, so that this
class is tested without ROS.

Sensor changes are kept in order. The supervision tracks a shuttle from section to section by the
pulses of the sensors it passes (about 0.5 s each at 0.2 m/s) and reads the sensors only every
80 ms. If its loop pauses for longer than a pulse (a busy computer: pauses of 1 to 3 s were seen
on a laptop running Gazebo and MoveIt), it never sees the shuttle pass that sensor; at the next
sensor, two sections further, it takes the shuttle for a new one (NAV_2 next to NAV_1 with a single
shuttle on the conveyor), and the phantom then blocks the routes of the real one. GpioPlc therefore
records every change of the sensors and getCapteur() hands them to the supervision one per call,
oldest first: after a pause the supervision replays what it missed, in order, at its own pace.
"""

from collections import deque
import json
import math
import threading

from montrac_conveyor import devices


def as_bit(value):
    """0 or 1 from a GPIO value (NaN or missing: 0)."""
    if value is None or not math.isfinite(value):
        return 0
    return 1 if value >= 0.5 else 0


class GpioPlc:

    def __init__(self, publish, now, link_timeout_s=1.0, max_sensor_changes=1000):
        """publish(groups, names, values): sends the command table to the GPIO controller.

        groups is a list of GPIO names, names and values lists of lists (one per group).
        now(): current time in seconds.
        max_sensor_changes: sensor changes kept for the supervision (oldest dropped beyond, and
        counted in sensor_changes_dropped).
        """
        self._publish = publish
        self._now = now
        self._link_timeout_s = link_timeout_s
        self._lock = threading.Lock()
        self._states = {}
        self._states_time = None
        self._desired = {}   # commands given so far: 'ST1/release' -> 1.0
        self._sensor_changes = deque()   # sensor values after each change, not yet read
        self._max_sensor_changes = max_sensor_changes
        self._last_sensors = None
        self.sensor_changes_dropped = 0
        self.ip = 'ros2_control'   # shown by the supervision in place of the PLC address

    # --- states, from <ns>/gpio_controller/gpio_states -----------------------------------------

    def on_states(self, groups, names, values):
        with self._lock:
            for group, group_names, group_values in zip(groups, names, values):
                for name, value in zip(group_names, group_values):
                    self._states[f'{group}/{name}'] = value
            self._states_time = self._now()
            sensors = self._sensor_bits()
            if sensors != self._last_sensors:
                self._last_sensors = sensors
                if len(self._sensor_changes) >= self._max_sensor_changes:
                    self._sensor_changes.popleft()
                    self.sensor_changes_dropped += 1
                self._sensor_changes.append(sensors)

    def _sensor_bits(self):
        return {name: as_bit(self._states.get(devices.sensor_interface(name)))
                for name in devices.SENSORS}

    def pending_sensor_changes(self):
        """Sensor changes the supervision has not read yet (0 when it keeps up)."""
        with self._lock:
            return len(self._sensor_changes)

    def state(self, interface):
        with self._lock:
            return self._states.get(interface)

    @property
    def connected(self):
        """True while states arrive and the hardware reports the PLC as connected."""
        with self._lock:
            fresh = self._states_time is not None and \
                self._now() - self._states_time <= self._link_timeout_s
            return fresh and as_bit(self._states.get(devices.PLC_CONNECTED)) == 1

    def getCapteur(self):  # noqa: N802 (name used by the supervision)
        """Sensors and outputs, in the JSON format of AutomateConvoyeur.getCapteur().

        The sensors are the oldest change not read yet (see the module documentation), or the
        current values when there is none; switch feedbacks and outputs are the current values.
        """
        connected = self.connected
        with self._lock:
            if self._sensor_changes:
                capteurs = dict(self._sensor_changes.popleft())
            else:
                capteurs = self._sensor_bits()
            for name, interface in devices.FEEDBACK_NAMES.items():
                capteurs[name] = as_bit(self._states.get(interface))
            actionneurs = {
                name: as_bit(self._states.get(devices.output_interface(name)))
                for name in devices.STOPS + devices.INDEXERS
            }
        return json.dumps({'connected': connected, 'capteurs': capteurs,
                           'actionneurs': actionneurs})

    # --- commands, to <ns>/gpio_controller/commands ----------------------------------------------

    def setActionneur(self, actionneur, valeur):  # noqa: N802
        """Stop ST* (1 let pass, 0 stop) or indexer PI* (1 engaged), by name."""
        name = str(actionneur).strip()
        if name not in devices.STOPS + devices.INDEXERS:
            raise ValueError(f'Unknown output (ST or PI expected): {actionneur}')
        if not self.connected:
            raise ConnectionError('Conveyor not connected')
        self.set_command(devices.output_interface(name), 1.0 if int(valeur) != 0 else 0.0)
        return True

    def setAiguillage(self, aiguillage):  # noqa: N802
        """Switch request 'A1 Droite' (right) or 'A1 Gauche' (left)."""
        parts = str(aiguillage).split()
        if len(parts) != 2 or parts[0] not in devices.SWITCHES or \
                parts[1] not in ('Droite', 'Gauche'):
            raise ValueError(f'Unknown switch: {aiguillage}')
        if not self.connected:
            raise ConnectionError('Conveyor not connected')
        self.set_command(devices.direction_interface(parts[0]),
                         1.0 if parts[1] == 'Droite' else 0.0)
        return True

    def set_command(self, interface, value):
        """Sets one command and sends the whole table (see command_table())."""
        with self._lock:
            changed = self._desired.get(interface) != value
            self._desired[interface] = value
        if changed:
            self.republish()

    def command(self, interface):
        with self._lock:
            return self._desired.get(interface)

    def command_table(self):
        """Every command given so far, grouped by GPIO.

        The GPIO controller keeps only the last message it received and applies it at each cycle,
        so a message always carries all the commands: a message with one command only would make
        the controller drop a command sent just before it, in the same cycle.
        """
        with self._lock:
            by_group = {}
            for interface, value in sorted(self._desired.items()):
                group, name = interface.split('/', 1)
                by_group.setdefault(group, ([], []))
                by_group[group][0].append(name)
                by_group[group][1].append(float(value))
        groups = list(by_group)
        return groups, [by_group[g][0] for g in groups], [by_group[g][1] for g in groups]

    def republish(self):
        groups, names, values = self.command_table()
        if groups:
            self._publish(groups, names, values)
