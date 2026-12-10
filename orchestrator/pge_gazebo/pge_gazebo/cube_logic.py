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

"""Where the cube is, in the Gazebo test of the cycle (no ROS here, tested alone).

The gripper fingers are not simulated, so the cube is not grasped by contact. It is a kinematic
model that the cube node moves:

* free: it stays where it was put (at the start, on the table spot of the first pick);
* held: from a close request of the gripper with the TCP on the cube, it follows the TCP;
* on a shuttle: from an open request above a shuttle's top plate, it rides on that shuttle.

Poses are (position (x, y, z), yaw) in the world of Gazebo: the cube stays upright, like the
gripper that points straight down at every place.
"""

import math

# Top plate of the twin's shuttle model (room315_shuttle): centre 0.093 m behind the reference
# point of the shuttle and 0.0785 m above it (mesh shuttle.STL and its pose in the model).
PLATE_CENTRE = (-0.093, 0.0, 0.0785)


def compose(parent, child):
    """Pose `child`, given in the frame of `parent`, in the frame of `parent`'s parent."""
    (px, py, pz), pyaw = parent
    (cx, cy, cz), cyaw = child
    c, s = math.cos(pyaw), math.sin(pyaw)
    return (px + c * cx - s * cy, py + s * cx + c * cy, pz + cz), _wrap(pyaw + cyaw)


def relative(parent, pose):
    """Pose `pose` in the frame of `parent` (both given in the same frame)."""
    (px, py, pz), pyaw = parent
    (x, y, z), yaw = pose
    c, s = math.cos(pyaw), math.sin(pyaw)
    dx, dy = x - px, y - py
    return (c * dx + s * dy, -s * dx + c * dy, z - pz), _wrap(yaw - pyaw)


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Cube:

    def __init__(self, pose, size=0.05, grasp_tolerance_m=0.03, plate_tolerance_m=0.06):
        self.size = size
        self.grasp_tolerance_m = grasp_tolerance_m
        self.plate_tolerance_m = plate_tolerance_m
        self.state = 'free'
        self.pose = pose
        self.relative = None     # pose in the frame of the TCP (held) or of the shuttle
        self.shuttle = None

    def where(self):
        if self.state == 'held':
            return 'held by the gripper'
        if self.state == 'on_shuttle':
            return f'on {self.shuttle}'
        (x, y, z), _ = self.pose
        return f'free at ({x:.3f}, {y:.3f}, {z:.3f})'

    def update(self, tcp, shuttles):
        """Current pose; tcp and shuttles[name] are the latest poses (None if not known yet)."""
        if self.state == 'held' and tcp is not None:
            self.pose = compose(tcp, self.relative)
        elif self.state == 'on_shuttle' and shuttles.get(self.shuttle) is not None:
            self.pose = compose(shuttles[self.shuttle], self.relative)
        return self.pose

    def close(self, tcp, shuttles):
        """Close request of the gripper: take the cube if the TCP is on it. Returns a message."""
        self.update(tcp, shuttles)
        if self.state == 'held' or tcp is None:
            return None
        distance = math.dist(tcp[0], self.pose[0])
        if distance > self.grasp_tolerance_m:
            return f'gripper closed {distance:.3f} m from the cube: nothing taken'
        before = self.where()
        self.state, self.shuttle = 'held', None
        self.relative = relative(tcp, self.pose)
        return f'cube taken (it was {before})'

    def open(self, tcp, shuttles):
        """Open (or init) request: put the cube down, on a shuttle if one is under it."""
        if self.state != 'held':
            return None
        self.update(tcp, shuttles)
        (x, y, z), yaw = self.pose
        for name, shuttle in sorted(shuttles.items()):
            if shuttle is None:
                continue
            (plate_x, plate_y, plate_z), _ = compose(shuttle, (PLATE_CENTRE, 0.0))
            near = math.hypot(x - plate_x, y - plate_y) <= self.plate_tolerance_m
            resting = -0.01 <= z - self.size / 2 - plate_z <= 0.03
            if near and resting:
                self.pose = ((x, y, plate_z + self.size / 2), yaw)
                self.state, self.shuttle = 'on_shuttle', name
                self.relative = relative(shuttle, self.pose)
                return f'cube put on {name}'
        self.state, self.relative = 'free', None
        return f'cube put down at ({x:.3f}, {y:.3f}, {z:.3f})'
