import math

import pytest

from mfja_yaskawa_pick_place.geometry import (
    above, joint_detour, quaternion_multiply, rotate, tcp_from_tool, to_child, to_parent,
    tool_from_tcp, yaw_quaternion,
)


def close(a, b, tolerance):
    return all(abs(x - y) <= tolerance for x, y in zip(a, b))


def test_rotate_about_z():
    assert close(rotate(yaw_quaternion(math.pi / 2), (1.0, 0.0, 0.0)), (0.0, 1.0, 0.0), 1e-12)


def test_tcp_below_tool_when_tool_points_down():
    down = (1.0, 0.0, 0.0, 0.0)  # half turn about x: tool z axis along -z
    tool = tool_from_tcp((0.3, -0.2, 0.1), down, 0.1182)
    assert close(tool, (0.3, -0.2, 0.2182), 1e-12)
    assert close(tcp_from_tool(tool, down, 0.1182), (0.3, -0.2, 0.1), 1e-12)


def test_above():
    assert above((1.0, 2.0, 3.0), 0.085) == (1.0, 2.0, 3.085)


def test_frame_change_round_trip():
    # A frame turned a quarter turn about z and shifted, as base_link is in MoveIt's model frame.
    frame = ((0.171, 0.2, 0.613), yaw_quaternion(math.pi / 2))
    position, orientation = to_parent(frame, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
    assert close(position, (0.171, 1.2, 0.613), 1e-12)
    assert close(orientation, quaternion_multiply(frame[1], (1.0, 0.0, 0.0, 0.0)), 1e-12)
    back = to_child(frame, position, orientation)
    assert close(back[0], (1.0, 0.0, 0.0), 1e-12)
    assert close(back[1], (1.0, 0.0, 0.0, 0.0), 1e-12)


def test_joint_detour():
    direct = [(0.0, 0.0), (0.25, 0.5), (1.0, 2.0)]
    assert joint_detour(direct) < 1e-12
    detour = [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0), (1.0, 1.0)]
    assert abs(joint_detour(detour) - 0.5) < 1e-12


@pytest.mark.parametrize('q', [(1.0, 0.0, 0.0, 0.0), (0.707388, -0.706825, 0.0, 0.0)])
def test_grasp_orientations_point_the_tool_down(q):
    assert close(rotate(q, (0.0, 0.0, 1.0)), (0.0, 0.0, -1.0), 1e-6)
