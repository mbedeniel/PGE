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

"""Start an arm as the operator does before a cycle: point-queue mode, then arm_controller active.

    ros2 run pge_gazebo start_arm --namespace yaskawa_RIGHT

The same two steps as in the Yaskawa README (start_point_queue_mode, then switch_controllers
--activate arm_controller), each retried until the arm's interfaces are up. Exits 0 when the arm
can move, 1 if it could not be started within --timeout seconds.
"""

import argparse
import sys
import time

from controller_manager_msgs.srv import ListControllers
from controller_manager_msgs.srv import SwitchController
from motoros2_interfaces.msg import MotionReadyEnum
from motoros2_interfaces.srv import StartPointQueueMode
import rclpy

STEP_TIMEOUT_S = 10.0


def call(node, client, request):
    if not client.wait_for_service(timeout_sec=1.0):
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=STEP_TIMEOUT_S)
    return future.result()


def start(node, namespace, deadline):
    queue = node.create_client(StartPointQueueMode, f'/{namespace}/start_point_queue_mode')
    controllers = node.create_client(ListControllers,
                                     f'/{namespace}/controller_manager/list_controllers')
    switch = node.create_client(SwitchController,
                                f'/{namespace}/controller_manager/switch_controller')
    state = None
    while time.monotonic() < deadline:
        answer = call(node, controllers, ListControllers.Request())
        states = {c.name: c.state for c in answer.controller} if answer else {}
        state = states.get('arm_controller')
        if state == 'active':
            node.get_logger().info(f'/{namespace}: arm_controller active, the arm can move.')
            return True
        if state == 'inactive':
            mode = call(node, queue, StartPointQueueMode.Request())
            if mode is not None and mode.result_code.value == MotionReadyEnum.READY:
                node.get_logger().info(f'/{namespace}: start_point_queue_mode -> READY.')
                call(node, switch, SwitchController.Request(
                    activate_controllers=['arm_controller'],
                    strictness=SwitchController.Request.STRICT))
                continue
        time.sleep(1.0)
    node.get_logger().error(f'/{namespace}: arm not started (arm_controller {state}).')
    return False


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--namespace', default='yaskawa_RIGHT')
    parser.add_argument('--timeout', type=float, default=300.0)
    options, ros_args = parser.parse_known_args(args)
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = rclpy.create_node('start_arm')
    try:
        ok = start(node, options.namespace, time.monotonic() + options.timeout)
    except KeyboardInterrupt:
        ok = False
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)
