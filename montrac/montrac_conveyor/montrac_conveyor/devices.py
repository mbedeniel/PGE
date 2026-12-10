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

"""Devices of the right Montrac and the names they have at each level.

GPIO interfaces: montrac_description/ros2_control/montrac_io.xacro.
Topic names: team document "Interfaces ROS 2 du convoyeur a navettes" (/conveyor/...).
Supervision names: montrac_logique.py (PS1, D1D, ST1, ...).
"""

SWITCHES = ('A1', 'A2', 'A11', 'A12')
STOPS = ('ST1', 'ST2', 'ST3', 'ST4', 'ST5', 'ST20', 'ST21', 'ST22', 'ST23', 'ST24')
INDEXERS = ('PI1', 'PI2', 'PI7', 'PI8')
SENSORS = (
    'PS1', 'PS2', 'PS3', 'PS4', 'PS5', 'PS20', 'PS21', 'PS22', 'PS23', 'PS24',
    'CP1', 'CP2', 'CP9', 'CP10', 'CPI1', 'CPI2', 'CPI7', 'CPI8',
)

# GPIO interfaces.
RELEASE = 'release'
ENGAGE = 'engage'
DIRECTION = 'direction'
RIGHT = 'right'
LEFT = 'left'
DETECTED = 'detected'
PLC_CONNECTED = 'plc/connected'

# Position feedback of the switches, as the supervision names it: D<n>D right, D<n>G left.
FEEDBACK_NAMES = {
    f'D{switch[1:]}{side_letter}': f'{switch}/{side}'
    for switch in SWITCHES
    for side_letter, side in (('D', RIGHT), ('G', LEFT))
}


# Posts of the conveyor: supervision section and the presence sensor of the post (at its stop).
POST_SENSORS = {'T1_P1': 'PS22', 'T2_P2': 'PS21', 'T3_P3': 'PS2', 'T4_P4': 'PS3'}

# Presence sensor and stop just before each switch, on each track that enters it (sections of the
# supervision: AIGUILLAGE_SORTIE and NOM_STOP_TRONCON of montrac_logique.py; in the rail file of
# montrac_description, each stop is 7 to 10 cm before its switch). A shuttle that passes one of
# these stops while it is open is on the switch within a second.
SWITCH_APPROACHES = {
    'A1': (('PS1', 'ST1'),),                      # from T0_GAUCHE
    'A2': (('PS4', 'ST4'), ('PS5', 'ST5')),       # from T0_BAS, from T8_BAS_D
    'A11': (('PS20', 'ST20'),),                   # from T0_DROITE
    'A12': (('PS23', 'ST23'), ('PS24', 'ST24')),  # from T0_HAUT, from T6_OUEST
}

# Stations of the orchestrator (MR<n>, Montrac Right station n): the posts in front of the HC10.
STATIONS = {'MR1': 'T1_P1', 'MR2': 'T2_P2'}


def sensor_interface(name):
    return f'{name}/{DETECTED}'


def output_interface(name):
    """Command (and read-back state) of a stop or an indexer."""
    return f'{name}/{RELEASE if name.startswith("ST") else ENGAGE}'


def direction_interface(switch):
    return f'{switch}/{DIRECTION}'


def sensor_topic(name):
    """/conveyor/ps1, /conveyor/cpi7, ... (relative to the node namespace)."""
    return name.lower()


def feedback_topic(switch, side):
    """/conveyor/a1/right, /conveyor/a1/left, ..."""
    return f'{switch.lower()}/{side}'
