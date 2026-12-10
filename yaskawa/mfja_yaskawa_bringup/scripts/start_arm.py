#!/usr/bin/env python3
"""Start an arm as the operator does before a motion: point-queue mode, then arm_controller.

    ros2 run mfja_yaskawa_bringup start_arm.py --robot right
    ros2 run mfja_yaskawa_bringup start_arm.py --robot right --stay

Steps 2 to 4 of the procedure in the Yaskawa README, with the same checks:
  1. wait until arm_controller is loaded in <ns>/controller_manager;
  2. check that ros2_control reads the arm where MotoROS2 says it is: every joint of
     <ns>/joint_state_broadcaster/joint_states within 0.01 rad of <ns>/joint_states (the hardware
     interface reads zeros until the states of MotoROS2 arrive);
  3. start_point_queue_mode (servos on, no motion). An answer other than READY stops here, with
     the reason given by MotoROS2 (key not on REMOTE, alarm, emergency stop...): it is not retried,
     so the servos never come on later by themselves;
  4. activate arm_controller: the arm holds its position.
Nothing is done if arm_controller is already active. Exits 0 when the arm can move, 1 otherwise;
if the activation fails once point-queue mode has started, stop_traj_mode is called.

--stay: keep running once the arm is started. On Ctrl+C (or when its launch stops), call
stop_traj_mode (step 6 of the procedure) once ros2_control, stopped by the same Ctrl+C, no longer
sends points: MotoROS2 refuses it while points remain, so it is repeated for up to 10 s. For the
real arms.
Works the same against the MotoROS2 imitation of the mock and of Gazebo.
"""

import argparse
import signal
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from motoros2_interfaces.msg import MotionReadyEnum
from motoros2_interfaces.srv import StartPointQueueMode
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

NAMESPACES = {'right': 'yaskawa_RIGHT', 'left': 'yaskawa_LEFT'}
CONTROLLER = 'arm_controller'
POSITION_TOLERANCE_RAD = 0.01
ANSWER_TIMEOUT_S = 10.0
# After Ctrl+C: ros2_control stops on the same signal; MotoROS2 refuses stop_traj_mode until its
# points are executed, so the request is repeated for up to STOP_WAIT_S.
STOP_DELAY_S = 1.0
STOP_WAIT_S = 10.0
STOP_ANSWER_S = 2.0


def position_gap(motoros2, ros2_control):
    """Largest joint difference between two JointState messages, over the joints of `motoros2`.

    None when a joint of `motoros2` is missing from `ros2_control`.
    """
    reference = dict(zip(ros2_control.name, ros2_control.position))
    gaps = []
    for name, value in zip(motoros2.name, motoros2.position):
        if name not in reference:
            return None
        gaps.append(abs(reference[name] - value))
    return max(gaps) if gaps else None


def _interrupt(_signum, _frame):
    raise KeyboardInterrupt


def _quiet_signals():
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)


class Arm(Node):

    def __init__(self, namespace):
        super().__init__('start_arm')
        self.namespace = namespace
        self.mode_started = False
        self.motoros2 = None
        self.ros2_control = None
        self.controllers = self.create_client(
            ListControllers, f'/{namespace}/controller_manager/list_controllers')
        self.switch = self.create_client(SwitchController,
                                         f'/{namespace}/controller_manager/switch_controller')
        self.queue = self.create_client(StartPointQueueMode,
                                        f'/{namespace}/start_point_queue_mode')
        self.stop = self.create_client(Trigger, f'/{namespace}/stop_traj_mode')
        self.create_subscription(JointState, f'/{namespace}/joint_states',
                                 self._on_motoros2, qos_profile_sensor_data)
        self.create_subscription(JointState, f'/{namespace}/joint_state_broadcaster/joint_states',
                                 self._on_ros2_control, qos_profile_sensor_data)

    def _on_motoros2(self, msg):
        if msg.name and len(msg.position) == len(msg.name):
            self.motoros2 = msg

    def _on_ros2_control(self, msg):
        if msg.name and len(msg.position) == len(msg.name):
            self.ros2_control = msg

    def call(self, client, request, wait_s=1.0, answer_s=ANSWER_TIMEOUT_S):
        """Answer of a service, or None if it is not offered within wait_s or does not answer."""
        if not client.wait_for_service(timeout_sec=max(wait_s, 0.1)):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=answer_s)
        return future.result() if future.done() else None

    def controller_state(self):
        answer = self.call(self.controllers, ListControllers.Request())
        if answer is None:
            return None
        return {c.name: c.state for c in answer.controller}.get(CONTROLLER, 'not loaded')

    def start(self, deadline):
        log = self.get_logger()
        name = f'/{self.namespace}'
        state = None
        while state != 'inactive':
            state = self.controller_state()
            if state == 'active':
                log.info(f'{name}: {CONTROLLER} already active, the arm can move.')
                self.mode_started = True
                return True
            if state != 'inactive':
                if time.monotonic() > deadline:
                    log.error(f'{name}: {CONTROLLER} {state or "unknown (no controller manager)"}'
                              '; nothing started.')
                    return False
                time.sleep(1.0)

        gap = None
        self.motoros2 = self.ros2_control = None
        while gap is None or gap > POSITION_TOLERANCE_RAD:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.motoros2 is not None and self.ros2_control is not None:
                gap = position_gap(self.motoros2, self.ros2_control)
            if time.monotonic() > deadline:
                seen = 'no joint states' if gap is None else f'largest gap {gap:.4f} rad'
                log.error(
                    f'{name}: ros2_control does not read the arm where MotoROS2 says it is '
                    f'({seen}); servos left off. Compare {name}/joint_states with '
                    f'{name}/joint_state_broadcaster/joint_states.')
                return False
        log.info(f'{name}: ros2_control reads the arm where MotoROS2 says it is '
                 f'(largest gap {gap:.5f} rad).')

        answer = self.call(self.queue, StartPointQueueMode.Request(),
                           wait_s=deadline - time.monotonic())
        if answer is None:
            log.error(f'{name}: start_point_queue_mode did not answer; servos left off.')
            return False
        code = answer.result_code.value
        if code != MotionReadyEnum.READY:
            log.error(
                f'{name}: start_point_queue_mode -> {code} {answer.message}. Servos left off, '
                'nothing is retried. Remove the cause (key on REMOTE, emergency stop released, '
                f'alarm cleared with {name}/reset_error), then start the arm again: this script, '
                'or steps 3 and 4 of the Yaskawa README.')
            return False
        self.mode_started = True
        log.info(f'{name}: start_point_queue_mode -> READY (servos on).')

        request = SwitchController.Request(
            activate_controllers=[CONTROLLER], strictness=SwitchController.Request.STRICT)
        request.timeout.sec = 5
        answer = self.call(self.switch, request)
        if answer is not None and answer.ok and self.controller_state() == 'active':
            log.info(f'{name}: {CONTROLLER} active: the arm holds its position and can move.')
            return True
        log.error(f'{name}: {CONTROLLER} could not be activated; ending point-queue mode.')
        self.end_mode()
        return False

    def end_mode(self):
        """stop_traj_mode, retried while MotoROS2 still has points to execute."""
        log = self.get_logger()
        name = f'/{self.namespace}'
        end = time.monotonic() + STOP_WAIT_S
        message = 'no answer'
        while time.monotonic() < end:
            answer = self.call(self.stop, Trigger.Request(), wait_s=1.0, answer_s=STOP_ANSWER_S)
            if answer is not None and answer.success:
                log.info(f'{name}: stop_traj_mode: point-queue mode ended.')
                self.mode_started = False
                return True
            if answer is not None:
                message = answer.message
            time.sleep(0.5)
        log.error(f'{name}: stop_traj_mode not accepted ({message}). Call it by hand: '
                  f'ros2 service call {name}/stop_traj_mode std_srvs/srv/Trigger')
        return False

    def hold(self):
        """Wait for Ctrl+C or SIGTERM, then end point-queue mode once no more points are sent."""
        log = self.get_logger()
        log.info(f'/{self.namespace}: Ctrl+C on this launch stops the arm, then ends point-queue '
                 'mode (stop_traj_mode).')
        try:
            while True:
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass
        _quiet_signals()
        time.sleep(STOP_DELAY_S)
        self.end_mode()


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--robot', choices=sorted(NAMESPACES), default='right')
    parser.add_argument('--namespace', default='',
                        help='MotoROS2 namespace (default: from --robot)')
    parser.add_argument('--timeout', type=float, default=120.0,
                        help='seconds to wait for the controllers and the joint states')
    parser.add_argument('--stay', action='store_true',
                        help='keep running; on Ctrl+C, end point-queue mode (real arms)')
    options, ros_args = parser.parse_known_args(args)
    namespace = options.namespace.strip('/') or NAMESPACES[options.robot]
    # Ctrl+C is handled here, so that stop_traj_mode can still be called after it.
    rclpy.init(args=[sys.argv[0]] + ros_args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _interrupt)
    node = Arm(namespace)
    ok = False
    try:
        ok = node.start(time.monotonic() + options.timeout)
        if ok and options.stay:
            node.hold()
    except KeyboardInterrupt:
        _quiet_signals()
        if node.mode_started:
            node.end_mode()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
