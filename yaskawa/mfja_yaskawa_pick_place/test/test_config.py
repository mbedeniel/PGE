import copy
from pathlib import Path

import pytest
import yaml

from mfja_yaskawa_pick_place.config import (
    check_config, check_goal, check_sequence, config_line, load_config,
)

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'montrac_cycle.yaml'


def raw():
    return yaml.safe_load(CONFIG.read_text(encoding='utf-8'))


def test_default_configuration_is_valid():
    config = load_config(CONFIG)
    assert config['namespace'] == 'yaskawa_RIGHT'
    kinds = {name: place['kind'] for name, place in config['places'].items()}
    assert {'table', 'montrac'} == set(kinds.values())
    assert config['speed_scaling'] <= 0.25
    check_sequence(config, 'YR1', 'MR1', 'YR2')


@pytest.mark.parametrize('change, message', [
    (lambda c: c['poses'].pop('handover'), 'poses'),
    (lambda c: c['poses']['home'].update(joints_rad=[0.0] * 5), 'poses.home.joints_rad'),
    (lambda c: c['places']['YR1'].update(kind='shelf'), 'places.YR1.kind'),
    (lambda c: c['places']['YR1'].update(taught='yes'), 'places.YR1.taught'),
    (lambda c: c['places'].update({'1A': {'kind': 'table', 'taught': False,
                                          'joints_rad': [0.0] * 6}}), 'invalid name'),
    (lambda c: [c['places'].pop(n) for n in [n for n, p in c['places'].items()
                                             if p['kind'] == 'montrac']], 'kind montrac'),
    (lambda c: c.update(speed_scaling=1.0), 'speed_scaling'),
    (lambda c: c.update(release_clearance_m=0.2), 'release_clearance_m'),
    (lambda c: c['gripper'].update(start_request='half'), 'gripper.start_request'),
    (lambda c: c['collision']['support_links'].pop('montrac'), 'collision.support_links'),
])
def test_invalid_configurations_are_refused(change, message):
    config = copy.deepcopy(raw())
    change(config)
    with pytest.raises(ValueError, match=message):
        check_config(config)


@pytest.mark.parametrize('table, montrac, back, message', [
    ('YR9', 'MR1', 'YR2', '--table YR9: unknown place'),
    ('MR1', 'MR1', 'YR2', '--table MR1: this place is a montrac place'),
    ('YR1', 'YR2', 'YR2', '--montrac YR2: this place is a table place'),
    ('YR1', 'MR1', 'MR2', '--back MR2: this place is a montrac place'),
])
def test_wrong_places_are_refused(table, montrac, back, message):
    with pytest.raises(ValueError, match=message):
        check_sequence(load_config(CONFIG), table, montrac, back)


def test_places_have_the_names_of_the_orchestrator():
    places = load_config(CONFIG)['places']
    assert {'YR1', 'YR2', 'YR3', 'MR1', 'MR2'} <= set(places)
    assert all(places[name]['kind'] == 'table' for name in ('YR1', 'YR2', 'YR3'))
    assert all(places[name]['kind'] == 'montrac' for name in ('MR1', 'MR2'))


@pytest.mark.parametrize('pick, place, message', [
    ('YR1', 'MR1', None),
    ('MR1', 'YR3', None),
    ('YR9', 'MR1', "pick_station 'YR9': unknown place"),
    ('YR1', '', "place_station '': unknown place"),
    ('MR2', 'MR2', 'both MR2'),
])
def test_goals_of_the_action_server(pick, place, message):
    reason = check_goal(load_config(CONFIG), pick, place)
    if message is None:
        assert reason is None
    else:
        assert message in reason


def test_taught_line_fits_the_configuration():
    joints = [0.1, -0.2, 0.3, 0.0, 1.5, -3.14159]
    for name, kind, section in (('home', None, 'poses'), ('T4', 'table', 'places')):
        config = copy.deepcopy(raw())
        entry = yaml.safe_load(config_line(name, joints, kind))
        config[section].update(entry)
        checked = check_config(config)[section][name]
        assert checked['taught'] is True
        assert checked['joints_rad'] == pytest.approx(joints, abs=1e-5)


TWIN = CONFIG.with_name('montrac_cycle_twin.yaml')


def test_twin_configuration_differs_only_by_the_montrac_stations_and_the_speed():
    """Places of the Gazebo test in the twin's Room 315: the taught table spots and poses, with
    MR1 and MR2 computed for the twin's rail (not taught)."""
    real, twin = load_config(CONFIG), load_config(TWIN)
    assert set(twin['places']) == set(real['places'])
    for name, place in twin['places'].items():
        if place['kind'] == 'montrac':
            assert place['taught'] is False
            assert place['joints_rad'] != real['places'][name]['joints_rad']
        else:
            assert place == real['places'][name]
    assert twin['poses'] == real['poses']
    assert twin['speed_scaling'] <= 0.25
    same = {k: v for k, v in real.items() if k not in ('places', 'speed_scaling')}
    assert {k: twin[k] for k in same} == same
