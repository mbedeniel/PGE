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

"""Faulty sensors replaced by the layout (faulty_sensors.py), with the team supervision.

The case of the real conveyor on 10/12/2026: PS22 and CPI8, the sensors of post P1, do not see
the shuttle. A shuttle leaving post P2 then became a ghost at P2 plus a new shuttle at PS24.
"""

import json

import pytest

from montrac_conveyor import devices
from montrac_conveyor.faulty_sensors import parse, plan, SensorSubstitution
from montrac_conveyor.gpio_plc import GpioPlc
from montrac_conveyor.montrac_logique import SupervisionMontrac

P1 = ('PS22', 'CPI8')


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def states(*on):
    """GPIO states with the sensors `on` at 1, the PLC connected."""
    groups, names, values = [], [], []
    for sensor in devices.SENSORS:
        groups.append(sensor)
        names.append([devices.sensor_interface(sensor).split('/')[1]])
        values.append([1.0 if sensor in on else 0.0])
    group, name = devices.PLC_CONNECTED.split('/')
    groups.append(group)
    names.append([name])
    values.append([1.0])
    return groups, names, values


def run(faulty, steps):
    """Feeds the states of `steps` (sensors on at each step) to GpioPlc and the supervision."""
    clock = Clock()
    plc = GpioPlc(lambda *args: None, clock, faulty_sensors=faulty)
    supervision = SupervisionMontrac(plc)
    for on in steps:
        clock.t += 0.5
        plc.on_states(*states(*on))
        while plc.pending_sensor_changes():
            supervision.capteurs_actuels = json.loads(plc.getCapteur())['capteurs']
            supervision._mettre_a_jour_detection(clock.t)
    tracked = {nav.nav_id: nav.troncon for nav in supervision.navettes.values()}
    return plc, tracked


# A shuttle stands at post P2, leaves it, goes through P1 (its sensors see nothing) and reaches
# PS24, as in the log of 10/12/2026.
LEAVE_P2 = [('PS21', 'CPI7'), (), ('PS24',)]


def test_parse():
    assert parse('PS22,CPI8') == ['PS22', 'CPI8']
    assert parse(' ps22  cpi8 ') == ['PS22', 'CPI8']
    assert parse('') == []


def test_rule_for_post_p1():
    rules = plan(P1)
    assert len(rules) == 1
    rule = rules[0]
    assert (rule.section, rule.substitute, rule.next_section) == ('T1_P1', 'PS22', 'T6_OUEST')
    assert rule.triggers == ('PS24',)
    assert set(rule.arming) == {'PS21', 'CP9', 'CPI7'}


def test_section_with_a_working_sensor_is_left_alone():
    assert plan(['PS22']) == []
    assert SensorSubstitution(['PS22']).uncovered == ('PS22',)


def test_unknown_sensor_is_refused():
    with pytest.raises(ValueError):
        plan(['PS99'])


def test_without_the_setting_the_shuttle_is_counted_twice():
    plc, tracked = run((), LEAVE_P2)
    assert tracked == {'NAV_1': 'T2_P2', 'NAV_2': 'T6_OUEST'}
    assert plc.substitution.added == 0


def test_with_the_setting_the_shuttle_is_followed_through_p1():
    plc, tracked = run(P1, LEAVE_P2)
    assert tracked == {'NAV_1': 'T6_OUEST'}
    assert plc.substitution.added == 1
    assert any('PS22 added before PS24' in event for event in plc.take_events())


def test_shuttle_called_to_p2_then_released():
    # From the central loop into P2 (CP9, then CPI7 and PS21), then through P1 to PS24.
    steps = [('PS20',), (), ('CP9',), ('CPI7', 'PS21'), (), ('PS24',)]
    _, tracked = run(P1, steps)
    assert tracked == {'NAV_1': 'T6_OUEST'}


def test_no_pulse_without_a_shuttle_entering_p2():
    # A shuttle standing at PS24 at start-up, whose sensor goes off and on again.
    plc, tracked = run(P1, [('PS24',), (), ('PS24',)])
    assert plc.substitution.added == 0
    assert tracked == {'NAV_1': 'T6_OUEST'}


def test_a_working_sensor_of_p1_is_used_and_reported():
    plc, tracked = run(P1, [('PS21', 'CPI7'), (), ('PS22',), (), ('PS24',)])
    assert plc.substitution.added == 0
    assert tracked == {'NAV_1': 'T6_OUEST'}
    assert any('PS22 seen on although listed as faulty' in event
               for event in plc.take_events())
