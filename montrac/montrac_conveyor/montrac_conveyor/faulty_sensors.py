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

"""Sensors that do not work, replaced by the layout of the conveyor.

The supervision follows a shuttle from a section to the next one by the sensors it passes, and
only to the next one. On the real conveyor (10/12/2026) the two sensors of post P1 (PS22 and CPI8,
section T1_P1) do not see the shuttle. A shuttle leaving post P2 (T2_P2) therefore goes through P1
unseen; at PS24 (T6_OUEST), which does not come right after T2_P2, the supervision takes it for a
new shuttle and keeps the old one at P2. That ghost then holds the switch A12 and reserves
T0_GAUCHE for itself, and the real shuttle waits at ST20 for good.

T6_OUEST can only be reached through T1_P1, and T1_P1 only from T2_P2 (TRANSITIONS of the
supervision). So when a shuttle has entered T2_P2 and PS24 then rises, that shuttle has gone
through P1. With PS22 and CPI8 listed as faulty, the sensor changes handed to the supervision get,
just before that rise, a pulse of PS22: the supervision moves the shuttle into T1_P1, then into
T6_OUEST, as if P1's sensors had worked. The rule is found from the supervision's tables, not
written for P1:

- a section P whose sensors are all faulty, followed by a section X that has P as its only way
  in and has a working sensor (the trigger);
- the working sensors of the sections before P arm it: a shuttle has entered one of them;
- a rise of a trigger while armed adds the pulse of P's first sensor, then disarms.

Nothing is added for a shuttle that stops in P (a call to post P1 is still not seen), nor at
start-up, nor when a sensor of P is seen working (the pass is then left to it, and the node logs
that a sensor listed as faulty works). The device topics keep the real values. The list is a
setting of the node (faulty_sensors), empty by default: give it only for sensors that are known
to be broken, and remove it once they are repaired.

No ROS here: tested in test/test_faulty_sensors.py.
"""

from dataclasses import dataclass, field

from montrac_conveyor.montrac_logique import CAPTEURS_TRONCONS
from montrac_conveyor.montrac_logique import TRANSITIONS


def parse(text):
    """'PS22, CPI8' or 'PS22 CPI8' -> ['PS22', 'CPI8'] (empty text: [])."""
    return [name.strip().upper() for name in str(text).replace(',', ' ').split() if name.strip()]


def _sensors_by_section():
    by_section = {}
    for sensor, section in CAPTEURS_TRONCONS:
        by_section.setdefault(section, []).append(sensor)
    return by_section


def _sections_before():
    before = {}
    for section, followers in TRANSITIONS.items():
        for follower in followers:
            if follower:
                before.setdefault(follower, []).append(section)
    return before


@dataclass
class Rule:
    """A section passed unseen (its sensors are all faulty), replaced by one sensor pulse."""

    section: str             # P, sensors all faulty
    substitute: str          # sensor of P given as a pulse
    sensors: tuple           # all the sensors of P
    next_section: str        # X, only reached through P
    triggers: tuple          # working sensors of X
    arming: tuple            # working sensors of the sections before P
    armed: bool = field(default=False)

    def describe(self):
        return (f'{self.section} ({", ".join(self.sensors)} faulty): a pulse of '
                f'{self.substitute} is given to the supervision when {"/".join(self.triggers)} '
                f'rises after a shuttle entered {"/".join(self.arming)}.')


def plan(faulty):
    """The rules for the faulty sensors (ValueError for a name the supervision does not know)."""
    faulty = set(faulty)
    known = {sensor for sensor, _ in CAPTEURS_TRONCONS}
    unknown = sorted(faulty - known)
    if unknown:
        raise ValueError(f'Unknown sensor(s): {", ".join(unknown)} '
                         f'(known: {", ".join(sorted(known))})')
    by_section = _sensors_by_section()
    before = _sections_before()
    rules = []
    for section, sensors in by_section.items():
        if not all(sensor in faulty for sensor in sensors):
            continue
        arming = tuple(sensor for previous in before.get(section, [])
                       for sensor in by_section.get(previous, []) if sensor not in faulty)
        for next_section in TRANSITIONS.get(section, ()):
            if not next_section or before.get(next_section) != [section]:
                continue
            triggers = tuple(sensor for sensor in by_section.get(next_section, [])
                             if sensor not in faulty)
            if triggers and arming:
                rules.append(Rule(section, sensors[0], tuple(sensors), next_section, triggers,
                                  arming))
    return rules


class SensorSubstitution:
    """Adds the pulses of the rules to the sensor changes (see the module documentation)."""

    def __init__(self, faulty):
        self.faulty = tuple(faulty)
        self.rules = plan(self.faulty)
        covered = {sensor for rule in self.rules for sensor in rule.sensors}
        self.uncovered = tuple(sensor for sensor in self.faulty if sensor not in covered)
        self.added = 0
        self._seen_working = set()

    def changes(self, previous, current, events):
        """Sensor values to hand to the supervision for the change previous -> current.

        previous: values before (None at start-up), current: values after (dicts name -> 0/1).
        events: list to which messages for the log are appended.
        Returns [current], or the added pulse followed by current.
        """
        if previous is None:
            for rule in self.rules:
                rule.armed = any(current.get(sensor) for sensor in rule.arming)
            return [current]

        def rose(sensor):
            return current.get(sensor) == 1 and previous.get(sensor) != 1

        result = []
        for rule in self.rules:
            seen = [sensor for sensor in rule.sensors if rose(sensor)]
            if seen:
                rule.armed = False
                for sensor in seen:
                    if sensor not in self._seen_working:
                        self._seen_working.add(sensor)
                        events.append(f'{sensor} seen on although listed as faulty: the shuttle '
                                      f'is followed by its own sensors (remove {sensor} from '
                                      'faulty_sensors once it is repaired).')
                continue
            trigger = next((sensor for sensor in rule.triggers if rose(sensor)), None)
            if trigger and rule.armed:
                pulse = dict(previous)
                pulse[rule.substitute] = 1
                result += [pulse, dict(previous)]
                rule.armed = False
                self.added += 1
                events.append(f'{rule.substitute} added before {trigger}: a shuttle went through '
                              f'{rule.section}, whose sensors are listed as faulty.')
            if any(rose(sensor) for sensor in rule.arming):
                rule.armed = True
        return result + [current]
