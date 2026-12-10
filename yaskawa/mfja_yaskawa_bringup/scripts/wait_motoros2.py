#!/usr/bin/env python3
"""Wait until MotoROS2 of an arm answers: its joint_states reach this computer.

    ros2 run mfja_yaskawa_bringup wait_motoros2.py --robot right

MotoROS2 runs on the robot controller and reaches ROS 2 through the micro-ROS agent of the PC.
Until <ns>/joint_states arrives, a message every 15 s says what to check. Once it arrives, the
joint positions and robot_status (if published) are printed, and the script exits 0. Exits 1
after --timeout seconds (0, the default: wait until Ctrl+C).
Used by the launch of the real cell before the ros2_control launch of the arm: the hardware
interface reads the arm's positions from <ns>/joint_states, and reads zeros until it arrives.
"""

import argparse
import sys
import time

import rclpy
from industrial_msgs.msg import RobotMode, RobotStatus, TriState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

NAMESPACES = {'right': 'yaskawa_RIGHT', 'left': 'yaskawa_LEFT'}
REMINDER_S = 15.0
STATUS_WAIT_S = 3.0


def tri_state(value):
    return {TriState.TRUE: 'yes', TriState.FALSE: 'no'}.get(value.val, 'unknown')


def describe(status):
    mode = {RobotMode.AUTO: 'AUTO', RobotMode.MANUAL: 'MANUAL'}.get(status.mode.val, 'unknown')
    text = (f'mode {mode}, e-stopped {tri_state(status.e_stopped)}, drives powered '
            f'{tri_state(status.drives_powered)}, motion possible '
            f'{tri_state(status.motion_possible)}, in error {tri_state(status.in_error)}')
    if status.error_codes:
        text += f' (codes {list(status.error_codes)})'
    return text


class Watch(Node):

    def __init__(self, namespace):
        super().__init__('wait_motoros2')
        self.joint_states = None
        self.status = None
        # Best effort receives MotoROS2's topics whatever QoS it publishes them with.
        self.create_subscription(JointState, f'/{namespace}/joint_states',
                                 self._on_joint_states, qos_profile_sensor_data)
        self.create_subscription(RobotStatus, f'/{namespace}/robot_status',
                                 self._on_status, qos_profile_sensor_data)

    def _on_joint_states(self, msg):
        if msg.name and len(msg.position) == len(msg.name):
            self.joint_states = msg

    def _on_status(self, msg):
        self.status = msg


def wait(node, namespace, timeout):
    log = node.get_logger()
    start = time.monotonic()
    last_reminder = start
    log.info(f'Waiting for MotoROS2 of /{namespace} ({namespace}/joint_states)...')
    while node.joint_states is None:
        rclpy.spin_once(node, timeout_sec=0.2)
        now = time.monotonic()
        if timeout > 0 and now - start > timeout:
            log.error(f'No /{namespace}/joint_states after {timeout:.0f} s.')
            return False
        if now - last_reminder > REMINDER_S:
            last_reminder = now
            log.warning(
                f'Still no /{namespace}/joint_states after {now - start:.0f} s. Check: the '
                'micro-ROS agent runs on this PC, the robot controller is on and MotoROS2 is '
                'connected to the agent, and this terminal uses the same ROS_DOMAIN_ID as '
                'MotoROS2.')
    end = time.monotonic() + STATUS_WAIT_S
    while node.status is None and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    positions = ', '.join(f'{name} {value:.4f}' for name, value
                          in zip(node.joint_states.name, node.joint_states.position))
    log.info(f'MotoROS2 of /{namespace} answers: {positions}.')
    if node.status is not None:
        log.info(f'/{namespace}/robot_status: {describe(node.status)}.')
    return True


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--robot', choices=sorted(NAMESPACES), default='right')
    parser.add_argument('--namespace', default='',
                        help='MotoROS2 namespace (default: from --robot)')
    parser.add_argument('--timeout', type=float, default=0.0,
                        help='seconds before giving up; 0: wait until Ctrl+C')
    options, ros_args = parser.parse_known_args(args)
    namespace = options.namespace.strip('/') or NAMESPACES[options.robot]
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = Watch(namespace)
    try:
        ok = wait(node, namespace, options.timeout)
    except KeyboardInterrupt:
        ok = False
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
