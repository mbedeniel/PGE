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

"""GpioPlc: the conveyor as the supervision sees it, from GPIO states and to GPIO commands."""

import json
import math

import pytest

from montrac_conveyor import devices
from montrac_conveyor.gpio_plc import GpioPlc
from montrac_conveyor.montrac_logique import SupervisionMontrac


class Clock:

    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def make():
    sent = []
    clock = Clock()
    plc = GpioPlc(lambda g, n, v: sent.append((g, n, v)), clock, link_timeout_s=1.0)
    return plc, sent, clock


def all_states(**overrides):
    """GPIO states as the controller publishes them: everything 0, plc connected."""
    values = {}
    for name in devices.SENSORS:
        values[devices.sensor_interface(name)] = 0.0
    for switch in devices.SWITCHES:
        values[f'{switch}/right'] = 0.0
        values[f'{switch}/left'] = 1.0
    for name in devices.STOPS + devices.INDEXERS:
        values[devices.output_interface(name)] = 0.0
    values[devices.PLC_CONNECTED] = 1.0
    values.update({k.replace('__', '/'): v for k, v in overrides.items()})
    groups = sorted({k.split('/')[0] for k in values})
    names = [[k.split('/')[1] for k in values if k.split('/')[0] == g] for g in groups]
    vals = [[values[f'{g}/{n}'] for n in ns] for g, ns in zip(groups, names)]
    return groups, names, vals


def test_feedback_names():
    assert devices.FEEDBACK_NAMES['D1D'] == 'A1/right'
    assert devices.FEEDBACK_NAMES['D12G'] == 'A12/left'
    assert len(devices.FEEDBACK_NAMES) == 8


def test_get_capteur_has_the_supervision_names():
    plc, _, _ = make()
    plc.on_states(*all_states(PS1__detected=1.0, A11__right=1.0, A11__left=0.0,
                              ST4__release=1.0, CPI7__detected=float('nan')))
    data = json.loads(plc.getCapteur())
    assert data['connected'] is True
    assert data['capteurs']['PS1'] == 1
    assert data['capteurs']['D11D'] == 1
    assert data['capteurs']['D11G'] == 0
    assert data['capteurs']['CPI7'] == 0   # NaN: no value yet
    assert data['actionneurs']['ST4'] == 1
    assert set(data['actionneurs']) == set(devices.STOPS + devices.INDEXERS)


def test_connected_needs_fresh_states_and_the_plc():
    plc, _, clock = make()
    assert not plc.connected
    plc.on_states(*all_states())
    assert plc.connected
    clock.t += 2.0
    assert not plc.connected   # no state for 2 s
    plc.on_states(*all_states(plc__connected=0.0))
    assert not plc.connected   # the hardware lost the PLC


def test_commands_are_sent_as_a_whole_table():
    plc, sent, _ = make()
    with pytest.raises(ConnectionError):
        plc.setActionneur('ST1', 1)
    plc.on_states(*all_states())
    assert plc.setActionneur('ST1', 1)
    assert plc.setAiguillage('A12 Droite')
    groups, names, values = sent[-1]
    table = {f'{g}/{n}': v for g, ns, vs in zip(groups, names, values) for n, v in zip(ns, vs)}
    assert table == {'ST1/release': 1.0, 'A12/direction': 1.0}
    count = len(sent)
    plc.setActionneur('ST1', 1)   # unchanged: nothing sent
    assert len(sent) == count
    plc.setAiguillage('A12 Gauche')
    assert plc.command('A12/direction') == 0.0
    with pytest.raises(ValueError):
        plc.setActionneur('ST7', 1)
    with pytest.raises(ValueError):
        plc.setAiguillage('A3 Droite')


def test_supervision_runs_on_gpio_plc():
    """One cycle of the team supervision on GpioPlc: a shuttle at PS1 opens ST1 (rule 2)."""
    plc, sent, _ = make()
    plc.on_states(*all_states(PS1__detected=1.0))
    supervision = SupervisionMontrac(plc)
    data = json.loads(plc.getCapteur())
    supervision.capteurs_actuels = data['capteurs']
    supervision.actionneurs_actuels = data['actionneurs']
    supervision._mettre_a_jour_detection(0.0)
    assert list(supervision.navettes) == ['NAV_1']
    stops, switches, indexers = supervision._calculer_consignes(0.0)
    supervision._appliquer_sorties_bas_niveau(stops, switches, indexers)
    assert plc.command('ST1/release') == 1.0
    assert all(not math.isnan(v) for _, _, vs in sent for group in vs for v in group)


def test_sensor_changes_are_handed_over_in_order():
    """A shuttle passes PS20 then PS23 while the supervision does not read: it still sees both."""
    plc, _, _ = make()
    plc.on_states(*all_states())
    plc.on_states(*all_states(PS20__detected=1.0))
    plc.on_states(*all_states(PS20__detected=1.0))   # no change: not recorded again
    plc.on_states(*all_states())
    plc.on_states(*all_states(PS23__detected=1.0))
    plc.on_states(*all_states(PS23__detected=1.0, A1__right=1.0, A1__left=0.0))
    assert plc.pending_sensor_changes() == 4
    seen = [json.loads(plc.getCapteur())['capteurs'] for _ in range(5)]
    assert [(c['PS20'], c['PS23']) for c in seen] == [(0, 0), (1, 0), (0, 0), (0, 1), (0, 1)]
    assert all(c['D1D'] == 1 for c in seen)   # switch feedback: always the current value
    assert plc.pending_sensor_changes() == 0


def test_oldest_sensor_changes_are_dropped_beyond_the_limit():
    sent = []
    plc = GpioPlc(lambda g, n, v: sent.append(1), Clock(), max_sensor_changes=3)
    for i in range(5):
        plc.on_states(*all_states(PS1__detected=float(i % 2)))
    assert plc.pending_sensor_changes() == 3
    assert plc.sensor_changes_dropped == 2


def test_supervision_does_not_count_a_shuttle_twice_after_a_pause():
    """The case seen in Gazebo on a busy laptop: one shuttle, the supervision paused while it
    passed PS20 (T0_DROITE). Without the recorded changes, PS23 (T0_HAUT) two sections further
    looked like a second shuttle (NAV_2)."""
    plc, _, _ = make()
    supervision = SupervisionMontrac(plc)

    def supervise():
        data = json.loads(plc.getCapteur())
        supervision.capteurs_actuels = data['capteurs']
        supervision.actionneurs_actuels = data['actionneurs']
        supervision._mettre_a_jour_detection(0.0)

    plc.on_states(*all_states(PS4__detected=1.0))   # the shuttle at T0_BAS
    supervise()
    assert {n: v.troncon for n, v in supervision.navettes.items()} == {'NAV_1': 'T0_BAS'}
    # Paused: the shuttle leaves PS4, passes PS20 and reaches PS23 meanwhile.
    for sensors in ({}, {'PS20__detected': 1.0}, {}, {'PS23__detected': 1.0}):
        plc.on_states(*all_states(**sensors))
    while plc.pending_sensor_changes():
        supervise()
    assert {n: v.troncon for n, v in supervision.navettes.items()} == {'NAV_1': 'T0_HAUT'}


def direction(sent, switch):
    """Last direction sent for a switch (None if never)."""
    for groups, names, values in reversed(sent):
        for g, ns, vs in zip(groups, names, values):
            if g == switch and devices.DIRECTION in ns:
                return vs[ns.index(devices.DIRECTION)]
    return None


def test_a_switch_does_not_turn_under_a_shuttle_that_passed_its_stop_open():
    plc, sent, clock = make()
    plc.on_states(*all_states())
    plc.setActionneur('ST20', 1)                      # stop open: the shuttle goes on
    plc.on_states(*all_states(PS20__detected=1.0, ST20__release=1.0))
    clock.t += 0.48
    plc.on_states(*all_states(PS20__detected=1.0, ST20__release=1.0))
    clock.t += 0.02
    plc.on_states(*all_states(ST20__release=1.0))     # off the sensor, on the switch
    assert plc.switch_busy('A11')
    assert plc.set_command(devices.direction_interface('A11'), 1.0) is False
    assert direction(sent, 'A11') is None             # nothing sent: A11 stays left
    assert 'A11 kept left' in plc.take_events()[0]
    clock.t += 3.9
    plc.on_states(*all_states(ST20__release=1.0))
    assert direction(sent, 'A11') is None
    clock.t += 0.2                                    # 4 s after it was last on the sensor
    plc.on_states(*all_states(ST20__release=1.0))
    assert not plc.switch_busy('A11')
    assert direction(sent, 'A11') == 1.0              # the request follows
    assert plc.take_events() == ['A11 clear: turned right as requested.']
    assert plc.switch_requests_held == 1


def test_a_shuttle_waiting_at_a_closed_stop_does_not_hold_the_switch():
    plc, sent, clock = make()
    plc.on_states(*all_states(PS20__detected=1.0))   # ST20 closed: the shuttle waits on PS20
    assert not plc.switch_busy('A11')
    assert plc.setAiguillage('A11 Droite') is True
    assert direction(sent, 'A11') == 1.0


def test_a_held_request_is_dropped_when_the_old_position_is_asked_again():
    plc, sent, clock = make()
    plc.on_states(*all_states(PS23__detected=1.0, ST23__release=1.0))   # A12 entered from T0_HAUT
    assert plc.set_command(devices.direction_interface('A12'), 1.0) is False
    assert plc.set_command(devices.direction_interface('A12'), 0.0) is True   # left: no turn
    clock.t += 5.0
    plc.on_states(*all_states())
    assert direction(sent, 'A12') == 0.0
    assert plc.take_events() == [
        'A12 kept left: a shuttle passed ST23 open and may be on it; right once it is clear '
        '(4.0 s).']


def test_supervision_does_not_turn_a11_under_the_shuttle_it_calls():
    """The derail of 10/12/2026: NAV_1 circulates, passes ST20 open, and is called to MR1 at once.
    The supervision asks A11 right for it; the request waits until the shuttle has left A11."""
    plc, sent, clock = make()
    supervision = SupervisionMontrac(plc)

    def step(**states):
        plc.on_states(*all_states(**states))
        data = json.loads(plc.getCapteur())
        supervision.capteurs_actuels = data['capteurs']
        supervision.actionneurs_actuels = data['actionneurs']
        supervision._mettre_a_jour_detection(clock.t)
        supervision._appliquer_sorties_bas_niveau(*supervision._calculer_consignes(clock.t))
        clock.t += 0.08

    step(PS20__detected=1.0)                          # NAV_1 found on PS20 (T0_DROITE)
    assert list(supervision.navettes) == ['NAV_1']
    step(PS20__detected=1.0, ST20__release=1.0)       # free: it circulates, ST20 open
    step(ST20__release=1.0)                           # off PS20: now on A11
    supervision.appeler_navette('T1_P1', None)        # START: called to MR1
    step(ST20__release=1.0)
    assert direction(sent, 'A11') in (None, 0.0)      # A11 not turned under it
    assert any('A11 kept left' in e for e in plc.take_events())
    for _ in range(60):                               # 4.8 s later the shuttle is clear
        step()
    assert direction(sent, 'A11') == 1.0
