import copy
from pathlib import Path

import pytest
import yaml

from mfja_yaskawa_pick_place.config import (
    check_config, check_sequence, config_line, load_config,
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
    check_sequence(config, 'T1', 'M1', 'T2')


@pytest.mark.parametrize('change, message', [
    (lambda c: c['poses'].pop('handover'), 'poses'),
    (lambda c: c['poses']['home'].update(joints_rad=[0.0] * 5), 'poses.home.joints_rad'),
    (lambda c: c['places']['T1'].update(kind='shelf'), 'places.T1.kind'),
    (lambda c: c['places']['T1'].update(taught='yes'), 'places.T1.taught'),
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
    ('T9', 'M1', 'T2', '--table T9: unknown place'),
    ('M1', 'M1', 'T2', '--table M1: this place is a montrac place'),
    ('T1', 'T2', 'T2', '--montrac T2: this place is a table place'),
    ('T1', 'M1', 'M2', '--back M2: this place is a montrac place'),
])
def test_wrong_places_are_refused(table, montrac, back, message):
    with pytest.raises(ValueError, match=message):
        check_sequence(load_config(CONFIG), table, montrac, back)


def test_taught_line_fits_the_configuration():
    joints = [0.1, -0.2, 0.3, 0.0, 1.5, -3.14159]
    for name, kind, section in (('home', None, 'poses'), ('T4', 'table', 'places')):
        config = copy.deepcopy(raw())
        entry = yaml.safe_load(config_line(name, joints, kind))
        config[section].update(entry)
        checked = check_config(config)[section][name]
        assert checked['taught'] is True
        assert checked['joints_rad'] == pytest.approx(joints, abs=1e-5)
