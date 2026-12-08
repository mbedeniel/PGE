"""Small pose helpers, without ROS, so that they can be tested on their own.

Positions are (x, y, z) in metres and orientations are quaternions (x, y, z, w).
"""

import math


def quaternion_multiply(a, b):
    """Hamilton product a * b of two (x, y, z, w) quaternions."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quaternion_conjugate(q):
    x, y, z, w = q
    return (-x, -y, -z, w)


def yaw_quaternion(yaw):
    """Rotation of `yaw` radians about z."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def rotate(q, vector):
    """Vector rotated by the unit quaternion q."""
    x, y, z, _ = quaternion_multiply(
        quaternion_multiply(q, (*vector, 0.0)), quaternion_conjugate(q))
    return (x, y, z)


def above(position, height):
    """Position `height` metres higher along z."""
    x, y, z = position
    return (x, y, z + height)


def tool_from_tcp(tcp_position, orientation, tcp_offset):
    """Position of the tool flange frame (tool0) for a TCP at `tcp_position`.

    The TCP lies `tcp_offset` metres along the z axis of tool0, with the same orientation.
    """
    offset = rotate(orientation, (0.0, 0.0, tcp_offset))
    return tuple(p - o for p, o in zip(tcp_position, offset))


def tcp_from_tool(tool_position, orientation, tcp_offset):
    """Position of the TCP for the tool flange frame (tool0) at `tool_position`."""
    offset = rotate(orientation, (0.0, 0.0, tcp_offset))
    return tuple(p + o for p, o in zip(tool_position, offset))


def to_parent(frame, position, orientation):
    """Pose given in a child frame, expressed in its parent frame.

    `frame` is the pose (position, orientation) of the child frame in the parent frame.
    """
    origin, rotation = frame
    moved = rotate(rotation, position)
    return (tuple(o + m for o, m in zip(origin, moved)),
            quaternion_multiply(rotation, orientation))


def to_child(frame, position, orientation):
    """Pose given in a parent frame, expressed in the child frame `frame` (inverse of to_parent)."""
    origin, rotation = frame
    inverse = quaternion_conjugate(rotation)
    offset = tuple(p - o for p, o in zip(position, origin))
    return rotate(inverse, offset), quaternion_multiply(inverse, orientation)


def joint_detour(points):
    """Largest distance (rad, per joint) of the points from the straight line, in joint space,
    between the first and the last point: 0 for a direct joint motion."""
    start, end = points[0], points[-1]
    delta = [b - a for a, b in zip(start, end)]
    length2 = sum(d * d for d in delta)
    worst = 0.0
    for point in points:
        offset = [p - a for p, a in zip(point, start)]
        t = sum(o * d for o, d in zip(offset, delta)) / length2 if length2 > 0.0 else 0.0
        t = min(1.0, max(0.0, t))
        worst = max(worst, max(abs(o - t * d) for o, d in zip(offset, delta)))
    return worst
