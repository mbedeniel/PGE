"""Load and check the configuration of the Montrac cycle (config/montrac_cycle.yaml)."""

import math
import re
from pathlib import Path

import yaml

KINDS = ('table', 'montrac')
POSES = ('home', 'handover')
GRIPPER_REQUESTS = ('init', 'open', 'close')
PLACE_NAME = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')


def default_config_path():
    from ament_index_python.packages import get_package_share_directory
    share = Path(get_package_share_directory('mfja_yaskawa_pick_place'))
    return share / 'config' / 'montrac_cycle.yaml'


def _vector(value, size, name):
    if (not isinstance(value, (list, tuple)) or len(value) != size
            or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                       and math.isfinite(v) for v in value)):
        raise ValueError(f'{name}: expected {size} finite numbers, got {value!r}.')
    return [float(v) for v in value]


def _number(value, low, high, name):
    if (not isinstance(value, (int, float)) or isinstance(value, bool)
            or not low < value < high):
        raise ValueError(f'{name}: expected a number between {low} and {high}, got {value!r}.')
    return float(value)


def _names(value, name):
    if not isinstance(value, list) or not value or not all(isinstance(v, str) and v for v in value):
        raise ValueError(f'{name}: expected a non-empty list of link names.')
    return list(value)


def _taught(entry, name):
    if not isinstance(entry, dict):
        raise ValueError(f'{name}: expected a mapping with taught and joints_rad.')
    if not isinstance(entry.get('taught'), bool):
        raise ValueError(f'{name}.taught: expected true or false.')
    return {'taught': entry['taught'],
            'joints_rad': _vector(entry.get('joints_rad'), 6, f'{name}.joints_rad')}


def check_config(config):
    """Return a checked copy of the configuration; raise ValueError on the first error."""
    if not isinstance(config, dict):
        raise ValueError('expected a mapping at the top of the file.')
    c = dict(config)
    for key in ('namespace', 'planning_group', 'frame', 'tool_link'):
        if not isinstance(c.get(key), str) or not c[key]:
            raise ValueError(f'{key}: expected a name.')
    c['tcp_offset_m'] = _number(c.get('tcp_offset_m'), 0.0, 0.5, 'tcp_offset_m')
    c['cube_size_m'] = _number(c.get('cube_size_m'), 0.01, 0.2, 'cube_size_m')

    poses = c.get('poses') or {}
    if set(poses) != set(POSES):
        raise ValueError(f'poses: give exactly {POSES}.')
    c['poses'] = {name: _taught(poses[name], f'poses.{name}') for name in POSES}

    places = c.get('places')
    if not isinstance(places, dict) or not places:
        raise ValueError('places: expected at least one table spot and one Montrac station.')
    checked = {}
    for name, entry in places.items():
        if not isinstance(name, str) or not PLACE_NAME.match(name):
            raise ValueError(f'places: invalid name {name!r} (letters, digits, underscores).')
        if not isinstance(entry, dict) or entry.get('kind') not in KINDS:
            raise ValueError(f'places.{name}.kind: expected one of {KINDS}.')
        checked[name] = {'kind': entry['kind'], **_taught(entry, f'places.{name}')}
    for kind in KINDS:
        if not any(p['kind'] == kind for p in checked.values()):
            raise ValueError(f'places: expected at least one place of kind {kind}.')
    c['places'] = checked

    c['approach_height_m'] = _number(c.get('approach_height_m'), 0.0, 0.4, 'approach_height_m')
    c['release_clearance_m'] = _number(
        c.get('release_clearance_m'), -1e-9, c['approach_height_m'], 'release_clearance_m')
    c['speed_scaling'] = _number(c.get('speed_scaling'), 0.0, 0.25 + 1e-9, 'speed_scaling')
    c['tcp_tolerance_m'] = _number(c.get('tcp_tolerance_m'), 0.0, 0.05, 'tcp_tolerance_m')
    c['joint_tolerance_rad'] = _number(
        c.get('joint_tolerance_rad'), 0.0, 0.1, 'joint_tolerance_rad')

    gripper = dict(c.get('gripper') or {})
    if gripper.get('start_request') not in GRIPPER_REQUESTS:
        raise ValueError(f'gripper.start_request: expected one of {GRIPPER_REQUESTS}.')
    for key, high in (('settle_s', 10.0), ('hold_s', 5.0), ('timeout_s', 30.0)):
        gripper[key] = _number(gripper.get(key), 0.0, high, f'gripper.{key}')
    c['gripper'] = gripper

    collision = dict(c.get('collision') or {})
    collision['gripper_links'] = _names(collision.get('gripper_links'), 'collision.gripper_links')
    support = collision.get('support_links') or {}
    if not isinstance(support, dict) or set(support) != set(KINDS):
        raise ValueError(f'collision.support_links: give the links for each of {KINDS}.')
    collision['support_links'] = {
        kind: _names(support[kind], f'collision.support_links.{kind}') for kind in KINDS}
    c['collision'] = collision
    return c


def load_config(path=None):
    path = Path(path) if path else default_config_path()
    with path.open(encoding='utf-8') as stream:
        return check_config(yaml.safe_load(stream))


def config_line(name, joints, kind=None):
    """Line of the configuration file for a taught pose (kind None) or place."""
    values = ', '.join(f'{value:.5f}' for value in joints)
    if kind is None:
        return f'  {name}: {{taught: true, joints_rad: [{values}]}}'
    return f'  {name}: {{kind: {kind}, taught: true, joints_rad: [{values}]}}'


def check_sequence(config, table, montrac, back):
    """Check the places chosen for a run: two table spots and one Montrac station."""
    places = config['places']
    for option, name, kind in (('--table', table, 'table'), ('--montrac', montrac, 'montrac'),
                               ('--back', back, 'table')):
        if name not in places:
            known = ', '.join(n for n, p in places.items() if p['kind'] == kind)
            raise ValueError(f'{option} {name}: unknown place (known {kind} places: {known}).')
        if places[name]['kind'] != kind:
            raise ValueError(f'{option} {name}: this place is a {places[name]["kind"]} place, '
                             f'not a {kind} place.')


def check_goal(config, pick_station, place_station):
    """Reason why a goal of pick_place_server is refused, or None if the two places are valid."""
    places = config['places']
    for field, name in (('pick_station', pick_station), ('place_station', place_station)):
        if name not in places:
            known = ', '.join(places)
            return f'{field} {name!r}: unknown place (known places: {known}).'
    if pick_station == place_station:
        return f'pick_station and place_station are both {pick_station}.'
    return None
