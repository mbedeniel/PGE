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

"""The cube of the cycle in Gazebo, moved with the gripper and the shuttles (see cube_logic.py).

Started by launch/room315_cycle.launch.py, with the TF topics of the arm remapped to /tf:
  1. puts the cube at the start place (YR1): joints of the places file, forward kinematics of
     MoveIt (<arm>/compute_fk), arm base at its pose in the twin (yaskawa_cell.yaml);
  2. then, at rate_hz: the TCP from the TF of the arm (base_link -> tool0, plus tcp_offset_m of
     the places file), the gripper requests from <arm>/joint_state_broadcaster/dynamic_joint_states
     (a close request takes the cube, an open or init request puts it down), the shuttles from their
     pose topics (/model/<shuttle>/pose, bridged from Gazebo), and the cube moved in Gazebo with
     /world/<world>/set_pose (bridged by the twin's launch).
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from control_msgs.msg import DynamicJointState
from geometry_msgs.msg import Pose
from geometry_msgs.msg import TransformStamped
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetPositionFK
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.msg import EntityFactory
from ros_gz_interfaces.srv import SetEntityPose
from ros_gz_interfaces.srv import SpawnEntity
from sensor_msgs.msg import JointState
from tf2_ros import Buffer
from tf2_ros import TransformListener
import yaml

from pge_gazebo.cube_logic import compose
from pge_gazebo.cube_logic import Cube

JOINTS = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']

CUBE_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>false</static>
    <link name="link">
      <kinematic>true</kinematic>
      <gravity>false</gravity>
      <inertial><mass>0.05</mass>
        <inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <visual name="visual">
        <geometry><box><size>{size} {size} {size}</size></box></geometry>
        <material><ambient>0.85 0.1 0.1 1</ambient><diffuse>0.85 0.1 0.1 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>
"""


def rotation(q):
    """Rotation matrix (rows) of a quaternion (x, y, z, w)."""
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def tcp_in_base(base_in_model, tool_in_model, offset):
    """TCP (position, yaw) in base_link from the poses of base_link and tool0 in the model frame.

    The TCP is on the z axis of tool0, `offset` from it; its yaw is that of the x axis of tool0.
    """
    (bp, bq), (tp, tq) = base_in_model, tool_in_model
    rb, rt = rotation(bq), rotation(tq)
    # Express in base_link: R_b^T (p_t - p_b) and R_b^T R_t.
    d = [tp[i] - bp[i] for i in range(3)]
    p = [sum(rb[k][i] * d[k] for k in range(3)) for i in range(3)]
    r = [[sum(rb[k][i] * rt[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    position = tuple(p[i] + offset * r[i][2] for i in range(3))
    return position, math.atan2(r[1][0], r[0][0])


class CubeNode(Node):

    def __init__(self):
        super().__init__('pge_cube')
        pick_share = get_package_share_directory('mfja_yaskawa_pick_place')
        gazebo_share = get_package_share_directory('mfja_yaskawa_gazebo')
        self.world = self.declare_parameter('world', 'room_315_only').value
        self.arm = self.declare_parameter('arm', 'right').value
        cell_file = self.declare_parameter(
            'cell_file', os.path.join(gazebo_share, 'config', 'yaskawa_cell.yaml')).value
        places_file = self.declare_parameter(
            'places_file', os.path.join(pick_share, 'config', 'montrac_cycle_twin.yaml')).value
        self.start_place = self.declare_parameter('start_place', 'YR1').value
        self.shuttle_models = list(self.declare_parameter(
            'shuttle_models', [f'room315_right_shuttle_{i}' for i in range(1, 5)]).value)
        self.name = self.declare_parameter('model_name', 'pge_cube').value
        rate_hz = self.declare_parameter('rate_hz', 20.0).value

        with open(cell_file, encoding='utf-8') as stream:
            cell = yaml.safe_load(stream)['robots'][self.arm]
        base = cell['room_315_pose']
        self.base = ((base['x'], base['y'], base['z']), base['yaw'])
        self.namespace = cell['namespace']
        with open(places_file, encoding='utf-8') as stream:
            places = yaml.safe_load(stream)
        self.offset = places['tcp_offset_m']
        self.size = places['cube_size_m']
        self.start_joints = places['places'][self.start_place]['joints_rad']

        self.cube = None
        self.spawning = False
        self.sent = None
        self.setting = False
        self.gripper = {}
        self.shuttles = {name: None for name in self.shuttle_models}
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.fk = self.create_client(GetPositionFK, f'/{self.namespace}/compute_fk')
        self.spawn = self.create_client(SpawnEntity, f'/world/{self.world}/create')
        self.set_pose = self.create_client(SetEntityPose, f'/world/{self.world}/set_pose')
        self.create_subscription(
            DynamicJointState, f'/{self.namespace}/joint_state_broadcaster/dynamic_joint_states',
            self._on_gripper, 10)
        for model in self.shuttle_models:
            self.create_subscription(TransformStamped, f'/model/{model}/pose',
                                     lambda msg, m=model: self._on_shuttle(m, msg), 10)
        self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(
            f'Cube {self.name}: starts at {self.start_place}, follows the gripper of '
            f'/{self.namespace} and the shuttles {", ".join(self.shuttle_models)}.')

    # --- inputs -------------------------------------------------------------------------------

    def _on_shuttle(self, model, msg):
        if msg.child_frame_id != model:   # the topic also carries the pose of the model's link
            return
        t, q = msg.transform.translation, msg.transform.rotation
        self.shuttles[model] = ((t.x, t.y, t.z), yaw_of((q.x, q.y, q.z, q.w)))

    def tcp(self):
        try:
            t = self.tf.lookup_transform('base_link', 'tool0', Time())
        except Exception:  # noqa: BLE001 (not there yet: the cube waits)
            return None
        p, q = t.transform.translation, t.transform.rotation
        r = rotation((q.x, q.y, q.z, q.w))
        position = (p.x + self.offset * r[0][2], p.y + self.offset * r[1][2],
                    p.z + self.offset * r[2][2])
        return compose(self.base, (position, math.atan2(r[1][0], r[0][0])))

    def _on_gripper(self, msg):
        if 'gripper' not in msg.joint_names:
            return
        values = msg.interface_values[msg.joint_names.index('gripper')]
        states = {n: v >= 0.5 for n, v in zip(values.interface_names, values.values)}
        rising = [n for n, on in states.items() if on and not self.gripper.get(n, False)]
        self.gripper = states
        if self.cube is None:
            return
        for request in rising:
            if request == 'close':
                message = self.cube.close(self.tcp(), self.shuttles)
            else:   # open, init: the fingers open
                message = self.cube.open(self.tcp(), self.shuttles)
            if message:
                self.get_logger().info(f'Gripper {request}: {message}.')

    # --- Gazebo -------------------------------------------------------------------------------

    def _tick(self):
        if self.cube is None:
            self._start()
            return
        pose = self.cube.update(self.tcp(), self.shuttles)
        if self.setting or not self.set_pose.service_is_ready():
            return
        if self.sent is not None:
            (x, y, z), yaw = pose
            (sx, sy, sz), syaw = self.sent
            if math.dist((x, y, z), (sx, sy, sz)) < 5e-4 and abs(yaw - syaw) < 2e-3:
                return
        self.setting = True
        self.sent = pose
        request = SetEntityPose.Request(
            entity=Entity(name=self.name, type=Entity.MODEL), pose=self._pose_msg(pose))
        self.set_pose.call_async(request).add_done_callback(self._on_set)

    def _on_set(self, future):
        self.setting = False
        if future.result() is None or not future.result().success:
            self.sent = None   # sent again at the next tick

    def _start(self):
        if self.spawning or not self.fk.service_is_ready() or not self.spawn.service_is_ready():
            return
        self.spawning = True
        request = GetPositionFK.Request(
            fk_link_names=['base_link', 'tool0'],
            robot_state=RobotState(joint_state=JointState(name=JOINTS,
                                                          position=list(self.start_joints))))
        self.fk.call_async(request).add_done_callback(self._on_fk)

    def _on_fk(self, future):
        response = future.result()
        ok = response is not None and response.error_code.val == MoveItErrorCodes.SUCCESS
        if not ok or len(response.pose_stamped) != 2:
            self.get_logger().warning('Forward kinematics of the start place failed; retrying.')
            self.spawning = False
            return
        poses = [((s.pose.position.x, s.pose.position.y, s.pose.position.z),
                  (s.pose.orientation.x, s.pose.orientation.y, s.pose.orientation.z,
                   s.pose.orientation.w)) for s in response.pose_stamped]
        start = compose(self.base, tcp_in_base(poses[0], poses[1], self.offset))
        request = SpawnEntity.Request(entity_factory=EntityFactory(
            name=self.name, allow_renaming=False,
            sdf=CUBE_SDF.format(name=self.name, size=self.size), pose=self._pose_msg(start)))
        self.spawn.call_async(request).add_done_callback(
            lambda f, pose=start: self._on_spawned(f, pose))

    def _on_spawned(self, future, pose):
        if future.result() is None or not future.result().success:
            self.get_logger().warning(f'Gazebo did not create {self.name}; retrying.')
            self.spawning = False
            return
        self.cube = Cube(pose, size=self.size)
        self.sent = pose
        self.get_logger().info(f'Cube {self.name} at {self.start_place}: {self.cube.where()}.')

    @staticmethod
    def _pose_msg(pose):
        (x, y, z), yaw = pose
        msg = Pose()
        msg.position.x, msg.position.y, msg.position.z = x, y, z
        msg.orientation.z, msg.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = CubeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
