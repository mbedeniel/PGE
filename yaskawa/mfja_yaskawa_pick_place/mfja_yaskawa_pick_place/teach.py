"""Print the configuration line of the current arm pose, to paste into config/montrac_cycle.yaml.

    ros2 run mfja_yaskawa_pick_place teach home
    ros2 run mfja_yaskawa_pick_place teach handover
    ros2 run mfja_yaskawa_pick_place teach YR1 --kind table
    ros2 run mfja_yaskawa_pick_place teach MR2 --kind montrac

Move the arm with the teach pendant (TEACH mode): this program only reads the joint states that
MotoROS2 (or its imitation) publishes; it never moves the arm. For a place, hold the open gripper
around the cube, gripper pointing straight down, at the height where it grasps the cube. The
values are the median of 20 joint-state samples.
"""

import argparse
import statistics
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState

from mfja_yaskawa_pick_place.config import KINDS, PLACE_NAME, POSES, config_line

JOINTS = [f'joint_{i}' for i in range(1, 7)]
SAMPLES = 20


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('name', help='home, handover, or the name of a place (YR1, MR2, ...)')
    parser.add_argument('--kind', choices=KINDS, help='kind of place (not for home and handover)')
    parser.add_argument('--namespace', default='yaskawa_RIGHT', help='namespace of the arm')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if args.name in POSES:
        if args.kind:
            parser.error(f'{args.name} is a pose, not a place: no --kind')
    elif not PLACE_NAME.match(args.name):
        parser.error('a place name has letters, digits and underscores, starting with a letter')
    elif not args.kind:
        parser.error(f'give the kind of place {args.name}: --kind table or --kind montrac')

    rclpy.init()
    node = rclpy.create_node('teach')
    samples = []

    def on_joints(msg):
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in JOINTS):
            samples.append([positions[name] for name in JOINTS])

    topic = f'/{args.namespace}/joint_states'
    node.create_subscription(JointState, topic, on_joints, qos_profile_sensor_data)
    try:
        end = time.monotonic() + 10.0
        while len(samples) < SAMPLES:
            if time.monotonic() > end:
                print(f'No joint states on {topic} within 10 s (is MotoROS2 or the mock running?).',
                      file=sys.stderr)
                return 1
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    joints = [statistics.median(column) for column in zip(*samples)]
    spread = max(max(column) - min(column) for column in zip(*samples))
    if spread > 0.001:
        print(f'Warning: the joints moved by up to {spread:.4f} rad during the reading; keep the '
              'arm still and teach again.', file=sys.stderr)
    section = 'poses' if args.name in POSES else 'places'
    print(f'# under {section}: in config/montrac_cycle.yaml')
    print(config_line(args.name, joints, args.kind))
    return 0


if __name__ == '__main__':
    sys.exit(main())
