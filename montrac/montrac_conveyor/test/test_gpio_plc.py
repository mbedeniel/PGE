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
