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

"""The cube of the Gazebo test: taken by the gripper, put on a shuttle, carried, taken back."""

import math

import pytest

from pge_gazebo.cube_logic import compose
from pge_gazebo.cube_logic import Cube
from pge_gazebo.cube_logic import PLATE_CENTRE
from pge_gazebo.cube_logic import relative

YR1 = ((-14.990, -2.374, 0.663), 1.6)
# Shuttle at rest at P1 in the twin (world), heading -x.
P1 = ((-15.4299, -3.8553, 0.8393), math.pi)


def on_plate(shuttle, size=0.05):
    """Pose of the cube centre resting on the middle of the shuttle's top plate."""
    (x, y, z), _ = compose(shuttle, (PLATE_CENTRE, 0.0))
    return (x, y, z + size / 2), shuttle[1]


def close(a, b, tol=1e-9):
    return math.dist(a[0], b[0]) < tol and abs(math.remainder(a[1] - b[1], 2 * math.pi)) < tol


def test_compose_and_relative_are_inverse():
    parent = ((1.0, 2.0, 0.5), 0.7)
    pose = ((-3.0, 0.4, 1.2), -2.0)
    assert close(compose(parent, relative(parent, pose)), pose)


def test_plate_centre_of_the_shuttle_at_p1():
    (x, y, z), _ = on_plate(P1)
    assert x == pytest.approx(-15.3369, abs=1e-4)
    assert y == pytest.approx(-3.8553, abs=1e-4)
    assert z == pytest.approx(0.9428, abs=1e-4)


def test_a_close_far_from_the_cube_takes_nothing():
    cube = Cube(YR1)
    tcp = ((-14.990, -2.374, 0.763), 1.6)   # 10 cm above
    assert 'nothing taken' in cube.close(tcp, {})
    assert cube.state == 'free'
    assert cube.update(((0, 0, 0), 0), {}) == YR1


def test_held_cube_follows_the_tcp_then_rides_the_shuttle():
    cube = Cube(YR1)
    assert cube.close(YR1, {}) == 'cube taken (it was free at (-14.990, -2.374, 0.663))'
    assert cube.state == 'held'
    tcp = ((-15.0, -2.8, 1.0), 0.3)
    assert close(cube.update(tcp, {}), tcp)

    # Put 3 mm above the plate (release clearance of the pick and place), 1 cm off its middle.
    target = on_plate(P1)
    (tx, ty, tz), tyaw = target
    tcp = ((tx + 0.01, ty, tz + 0.003), tyaw)
    shuttles = {'room315_right_shuttle_1': P1, 'room315_right_shuttle_2': None}
    assert cube.open(tcp, shuttles) == 'cube put on room315_right_shuttle_1'
    assert cube.state == 'on_shuttle'
    (x, y, z), _ = cube.pose
    assert z == pytest.approx(tz)                # resting on the plate
    assert x == pytest.approx(tx + 0.01)

    # The shuttle loops: the cube goes with it, at the same place on the plate.
    on_shuttle = relative(P1, cube.pose)
    moved = ((-14.0, -4.6, 0.8393), 0.5)
    pose = cube.update(tcp, {'room315_right_shuttle_1': moved})
    assert close(relative(moved, pose), on_shuttle)


def test_a_cube_put_away_from_any_shuttle_stays_where_it_is():
    cube = Cube(YR1)
    cube.close(YR1, {})
    tcp = ((-14.6, -2.3, 0.70), 0.2)
    message = cube.open(tcp, {'room315_right_shuttle_1': P1})
    assert message == 'cube put down at (-14.600, -2.300, 0.700)'
    assert cube.state == 'free'
    assert close(cube.update(((0, 0, 0), 0), {'room315_right_shuttle_1': P1}), tcp)


def test_unloading_takes_the_cube_from_the_shuttle():
    cube = Cube(YR1)
    cube.close(YR1, {})
    cube.open(on_plate(P1), {'s': P1})
    assert cube.state == 'on_shuttle'
    back = ((-15.4299 + 0.02, -3.8553, 0.8393), math.pi)   # back at P1, 2 cm further
    grasp = cube.update(None, {'s': back})
    assert cube.close(grasp, {'s': back}) == 'cube taken (it was on s)'
    assert cube.state == 'held'
    assert cube.open(grasp, {}).startswith('cube put down at')


def test_open_without_a_held_cube_does_nothing():
    cube = Cube(YR1)
    assert cube.open(YR1, {}) is None
    assert cube.state == 'free'
