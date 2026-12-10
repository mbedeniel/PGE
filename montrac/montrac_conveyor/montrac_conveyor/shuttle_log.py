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

"""One log line each time the supervision's view of a shuttle changes.

On the real conveyor (10/12/2026) the reason of a failed call was only found by recording the
navettes topic by hand: where the supervision believes each shuttle is, and what it decides for it
("STOP ST20 : ATTENTE A11->D", "RESERVE T0_GAUCHE", ...). conveyor_node now logs it. The topic is
published every 0.1 s; a line is written only when the section, the sensor, the target or the
decision of a shuttle changes, so a run of several minutes gives a few dozen lines.

No ROS here: tested in test/test_shuttle_log.py.
"""

import re

# Countdowns in the decisions ("DEGAGEMENT A12 (1.3s)") change at every publication: left out of
# the comparison, so that a hold gives one line, not one every 0.1 s.
_COUNTDOWN = re.compile(r'\(\d+(?:\.\d+)?\s*s\)')


def _key(shuttle):
    decision = _COUNTDOWN.sub('(t)', shuttle.get('decision') or '')
    return (shuttle.get('troncon'), shuttle.get('capteur'), shuttle.get('cible'), decision)


def changes(last, shuttles):
    """Lines for what changed since the previous call, and the reference for the next one.

    last: what the previous call returned ({} the first time).
    shuttles: the shuttles as published on the navettes topic, dicts with nav_id, troncon,
    capteur, cible and decision.
    Returns (reference, lines).
    """
    reference = {}
    lines = []
    for shuttle in shuttles:
        nav_id = shuttle['nav_id']
        key = _key(shuttle)
        reference[nav_id] = key
        if last.get(nav_id) == key:
            continue
        new = '' if nav_id in last else ' (new)'
        sensor = shuttle.get('capteur') or 'no sensor'
        target = shuttle.get('cible') or 'none'
        decision = shuttle.get('decision') or '-'
        lines.append(f'{nav_id}{new} in {shuttle.get("troncon")} ({sensor}), target {target}: '
                     f'{decision}')
    for nav_id in sorted(set(last) - set(reference)):
        lines.append(f'{nav_id} no longer tracked.')
    return reference, lines
