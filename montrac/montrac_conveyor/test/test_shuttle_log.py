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

"""Log lines of the shuttle supervision (shuttle_log.py), on states seen on the real conveyor."""

from montrac_conveyor import shuttle_log


def shuttle(nav_id, troncon, capteur, cible, decision):
    return {'nav_id': nav_id, 'troncon': troncon, 'capteur': capteur, 'cible': cible,
            'arrivee': False, 'decision': decision}


def test_one_line_per_change():
    free = shuttle('NAV_1', 'T0_HAUT', 'PS23', None, 'STi ACTIFS [ST23->ST1->ST4] | ')
    reference, lines = shuttle_log.changes({}, [free])
    assert lines == ['NAV_1 (new) in T0_HAUT (PS23), target none: STi ACTIFS [ST23->ST1->ST4] | ']

    # The topic is published every 0.1 s: the same state again gives no line.
    reference, lines = shuttle_log.changes(reference, [free])
    assert lines == []

    called = shuttle('NAV_1', 'T0_DROITE', 'PS20', 'T2_P2', 'STOP ST20 : ATTENTE A11->D')
    reference, lines = shuttle_log.changes(reference, [called])
    assert lines == ['NAV_1 in T0_DROITE (PS20), target T2_P2: STOP ST20 : ATTENTE A11->D']


def test_countdown_gives_one_line():
    first = shuttle('NAV_1', 'T0_HAUT', 'PS23', None, 'STOP ST23 : DEGAGEMENT A12 (2.4s)')
    later = shuttle('NAV_1', 'T0_HAUT', 'PS23', None, 'STOP ST23 : DEGAGEMENT A12 (1.3s)')
    reference, lines = shuttle_log.changes({}, [first])
    assert len(lines) == 1
    reference, lines = shuttle_log.changes(reference, [later])
    assert lines == []


def test_ghost_and_new_shuttle_are_visible():
    """The case of 10/12/2026: P1's sensors are blind, a second entry appears at PS24."""
    ghost = shuttle('NAV_1', 'T2_P2', 'CPI7', None, 'STi ACTIFS [ST21] | CANTON T6_OUEST (NAV_2)')
    real = shuttle('NAV_2', 'T6_OUEST', 'PS24', None, 'STi ACTIFS [ST24->ST1->ST4->ST20] | ')
    before = {'NAV_1': ('T2_P2', 'CPI7', None, 'STi ACTIFS [ST21->ST22->ST24->ST1] | ')}
    reference, lines = shuttle_log.changes(before, [ghost, real])
    assert lines == [
        'NAV_1 in T2_P2 (CPI7), target none: STi ACTIFS [ST21] | CANTON T6_OUEST (NAV_2)',
        'NAV_2 (new) in T6_OUEST (PS24), target none: STi ACTIFS [ST24->ST1->ST4->ST20] | ',
    ]

    # reset_tracking: both entries are forgotten.
    reference, lines = shuttle_log.changes(reference, [])
    assert lines == ['NAV_1 no longer tracked.', 'NAV_2 no longer tracked.']
    assert reference == {}
