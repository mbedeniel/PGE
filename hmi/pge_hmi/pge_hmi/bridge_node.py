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

"""ROS 2 node of the HMI: serves the page and relays it to the orchestrator, and to nothing else.

    ros2 launch pge_hmi hmi.launch.py          then open http://localhost:8080 in a browser

The node subscribes to the state topic of the orchestrator and is a client of its services
(start, stop, reset) and of its parameter service (the table spots, stations and shuttles that a
START may use, so that the page offers the same choices as the orchestrator's configuration). The
page reaches these and only these (gateway.py): the arm and the conveyor are driven by the
orchestrator, never by the HMI.
"""

import asyncio
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from pge_orchestrator_interfaces.msg import CycleState
from pge_orchestrator_interfaces.srv import StartCycle
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from std_srvs.srv import Trigger

from pge_hmi.gateway import BackendError, Gateway
from pge_hmi.server import HmiServer

STATE_TYPE = 'pge_orchestrator_interfaces/msg/CycleState'
CONFIG_PATH = '/hmi_config.json'


def orchestrator_interfaces(namespace, node_name):
    """Name of the state topic, and {service: (type name, type)} of the orchestrator."""
    ns = '/' + namespace.strip('/')
    services = {
        f'{ns}/start': ('pge_orchestrator_interfaces/srv/StartCycle', StartCycle),
        f'{ns}/stop': ('std_srvs/srv/Trigger', Trigger),
        f'{ns}/reset': ('std_srvs/srv/Trigger', Trigger),
        f'{ns}/{node_name}/get_parameters': ('rcl_interfaces/srv/GetParameters', GetParameters),
    }
    return f'{ns}/state', services


def page_config(state_topic, services):
    """The names the page uses, served as /hmi_config.json."""
    names = list(services)
    return {'stateTopic': state_topic, 'stateType': STATE_TYPE,
            'services': {'start': names[0], 'stop': names[1], 'reset': names[2],
                         'parameters': names[3]}}


def _settle(answer, future):
    """Hands the result of a ROS service future to the asyncio future of the page's call."""
    if answer.done():           # timed out meanwhile
        return
    if future.cancelled():
        answer.set_exception(BackendError('call cancelled'))
    elif future.exception() is not None:
        answer.set_exception(BackendError(str(future.exception())))
    else:
        answer.set_result(future.result())


class HmiBridge(Node):
    """The page's only access to ROS: the orchestrator's state topic and services."""

    def __init__(self, **kwargs):
        super().__init__('hmi_bridge', **kwargs)
        self.host = self.declare_parameter('host', 'localhost').value
        self.port = self.declare_parameter('port', 8080).value
        web_dir = self.declare_parameter('web_dir', '').value
        origins = self.declare_parameter('allowed_origins', '').value
        namespace = self.declare_parameter('orchestrator_namespace', 'orchestrator').value
        node_name = self.declare_parameter('orchestrator_node', 'orchestrator').value
        self.timeout_s = self.declare_parameter('service_timeout_s', 10.0).value
        self.depth = self.declare_parameter('history_depth', 10).value
        if not web_dir:
            web_dir = str(Path(get_package_share_directory('pge_hmi')) / 'web')

        self.state_topic, services = orchestrator_interfaces(namespace, node_name)
        self._service_clients = {name: (self.create_client(kind, name), kind)
                                 for name, (_, kind) in services.items()}
        self.gateway = Gateway(self, {self.state_topic: STATE_TYPE},
                               {name: type_name for name, (type_name, _) in services.items()},
                               self.depth, log=self._log)
        config = json.dumps(page_config(self.state_topic, services)).encode('utf-8')
        self.server = HmiServer(
            self.gateway, web_dir, self.host, self.port,
            allowed_origins=[o.strip() for o in origins.replace(',', ' ').split() if o.strip()],
            generated={CONFIG_PATH: ('application/json', config)}, log=self._log)
        self._subscription = None

    def start(self):
        """Opens the port (OSError if it is taken), then subscribes to the state topic."""
        self.server.start_thread()
        # Same QoS as the publisher: reliable, transient local, so that the last states of the
        # orchestrator arrive at once and none is missed (DONE is followed by IDLE within 1 ms).
        latched = QoSProfile(depth=self.depth, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._subscription = self.create_subscription(CycleState, self.state_topic,
                                                      self._on_state, latched)
        everywhere = self.host in ('', '0.0.0.0', '::')
        self.get_logger().info(
            f'HMI: open http://{"localhost" if everywhere else self.host}:{self.server.port} '
            f'in a browser; orchestrator: {self.state_topic.rsplit("/", 1)[0]}')
        if everywhere:
            self.get_logger().warning(
                'The HMI is reachable from the network: anyone who can open the page can start '
                'a cycle. Use it on a closed network only.')

    def stop(self):
        self.server.stop_thread()

    def _on_state(self, msg):
        self.server.call_soon(self.gateway.publish, self.state_topic, message_to_ordereddict(msg))

    def _log(self, level, text):
        # One call site per severity: rclpy refuses a second severity from the same line
        # ("Logger severity cannot be changed between calls").
        logger = self.get_logger()
        if level == 'error':
            logger.error(text)
        elif level == 'warn':
            logger.warning(text)
        else:
            logger.info(text)

    # ------------------------------------------------------------------ backend of the gateway
    async def call_service(self, name, _type_name, args):
        """Called in the server's loop: one service call of the orchestrator."""
        client, kind = self._service_clients[name]
        if not client.service_is_ready():
            raise BackendError(f'{name} is not available: is the orchestrator running?')
        request = kind.Request()
        try:
            set_message_fields(request, args)
        except (AttributeError, TypeError, ValueError) as error:
            raise BackendError(f'{name}: bad request ({error})') from None
        loop = asyncio.get_running_loop()
        answer = loop.create_future()
        future = client.call_async(request)
        future.add_done_callback(lambda done: loop.call_soon_threadsafe(_settle, answer, done))
        try:
            response = await asyncio.wait_for(answer, self.timeout_s)
        except asyncio.TimeoutError:
            try:
                client.remove_pending_request(future)
            except Exception:  # only cleaning up: the answer to the page matters
                pass
            raise BackendError(f'{name}: no answer within {self.timeout_s:g} s') from None
        return message_to_ordereddict(response)


def main(args=None):
    rclpy.init(args=args)
    node = HmiBridge()
    try:
        node.start()
    except OSError as error:
        node.get_logger().fatal(f'Cannot open {node.host}:{node.port}: {error}')
        node.destroy_node()
        rclpy.try_shutdown()
        return 1
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    main()
