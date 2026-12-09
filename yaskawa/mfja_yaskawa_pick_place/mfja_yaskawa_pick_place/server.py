"""Pick and place of the right HC10 as a ROS 2 action, for the orchestrator.

    ros2 run mfja_yaskawa_pick_place pick_place_server
    ros2 run mfja_yaskawa_pick_place pick_place_server --config my_places.yaml

In the namespace of the arm (namespace of config/montrac_cycle.yaml, yaskawa_RIGHT):

  pick_place              action mfja_yaskawa_interfaces/action/PickPlace
                          goal pick_station, place_station (places of the configuration file);
                          result success, message; feedback stage, place after each stage
  pick_place/check_ready  service std_srvs/srv/Trigger: success when MotoROS2 reports motion
                          possible, arm_controller and gripper_controller are active and MoveIt
                          answers (the checks of the command-line program pick_place)

One goal does what one phase of the command-line program does, with the same class Cell: the
checks, the start request of the gripper, home, pick at pick_station, home, put at place_station,
home. Cancelling the goal stops the motion in progress at once (MoveIt cancels it and
arm_controller holds the arm where it is), as Ctrl+C does in the command-line program; the run
stops at its next wait, at most a gripper pulse later. One goal at a time: a goal sent while
another runs is refused.

Before the first goal, the operator starts the arm as for the command-line program
(start_point_queue_mode, arm_controller active, yaskawa_moveit.launch.py running).

The motions run with their own node (pick_place_cell), spun by the thread of the goal as in the
command-line program; the action server and the service run on a second node (pick_place_server)
in a multi-threaded executor, so a cancel request is received while the goal runs.
"""

import argparse
import signal
import sys
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from std_srvs.srv import Trigger

from mfja_yaskawa_interfaces.action import PickPlace
from mfja_yaskawa_pick_place.config import check_goal, load_config
from mfja_yaskawa_pick_place.cycle import Cancelled, Cell

# Time given to a running goal to stop its motion when the server is stopped (Ctrl+C).
CLOSE_TIMEOUT_S = 15.0


class PickPlaceServer:

    def __init__(self, node, cell, config):
        self.node = node
        self.cell = cell
        self.config = config
        # One user of the cell at a time: a goal or a readiness check.
        self.busy = threading.Lock()
        self.closing = False
        self.prepared = False
        self.goals = 0
        namespace = config['namespace']
        group = ReentrantCallbackGroup()
        self.action_name = f'/{namespace}/pick_place'
        self.server = ActionServer(
            node, PickPlace, self.action_name, execute_callback=self.execute,
            goal_callback=self.on_goal, cancel_callback=self.on_cancel, callback_group=group)
        node.create_service(Trigger, f'{self.action_name}/check_ready', self.check_ready,
                            callback_group=group)
        node.get_logger().info(
            f'Action {self.action_name} and service {self.action_name}/check_ready ready; '
            f'places: {", ".join(config["places"])}.')

    # ------------------------------------------------------------------ service
    def check_ready(self, request, response):
        if not self.busy.acquire(blocking=False):
            response.success = False
            response.message = 'busy: a pick and place is running.'
            return response
        try:
            self.cell.should_stop = lambda: self.closing
            self.cell.check_ready()
            response.success = True
            response.message = 'ready: motion possible, controllers active, MoveIt answers.'
        except (RuntimeError, TimeoutError, Cancelled) as error:
            response.success = False
            response.message = str(error)
        finally:
            self.cell.should_stop = None
            self.busy.release()
        return response

    # ------------------------------------------------------------------ action
    def on_goal(self, goal_request):
        if self.closing or self.busy.locked():
            self.node.get_logger().warning(
                f'Goal {goal_request.pick_station} -> {goal_request.place_station} refused: '
                'another goal or check is running.')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_cancel(self, goal_handle):
        self.node.get_logger().info('Cancel requested: stopping the motion in progress.')
        return CancelResponse.ACCEPT

    def prepare(self):
        """Once per server: frame of MoveIt's model, grasp poses of every place, cube contacts."""
        if self.prepared:
            return
        self.cell.find_model_frame()
        self.cell.resolve_places(list(self.config['places']))
        self.cell.allow_cube_contacts()
        self.prepared = True

    def execute(self, goal_handle):
        pick = goal_handle.request.pick_station.strip()
        place = goal_handle.request.place_station.strip()
        if not self.busy.acquire(blocking=False):
            goal_handle.abort()
            return PickPlace.Result(success=False, message='busy: another goal is running.')
        try:
            reason = check_goal(self.config, pick, place)
            if reason:
                goal_handle.abort()
                return self.result(False, reason)
            self.goals += 1
            self.node.get_logger().info(f'Goal {self.goals}: {pick} -> {place}.')
            self.cell.should_stop = lambda: goal_handle.is_cancel_requested or self.closing
            self.cell.on_stage = lambda stage, at: goal_handle.publish_feedback(
                PickPlace.Feedback(stage=stage, place=at))
            self.cell.check_ready()
            self.cell.gripper_request(self.config['gripper']['start_request'], 'gripper_start')
            self.prepare()
            self.cell.go_pose('home')
            self.cell.pick_and_place(self.goals, pick, place)
            goal_handle.succeed()
            return self.result(True, f'cube taken at {pick} and put at {place}; the arm is home.')
        except Cancelled:
            goal_handle.canceled()
            return self.result(False, 'cancelled: the motion in progress was stopped; '
                                      'arm_controller holds the arm where it is.')
        except (RuntimeError, TimeoutError, ValueError) as error:
            goal_handle.abort()
            return self.result(False, str(error))
        finally:
            self.cell.should_stop = None
            self.cell.on_stage = None
            self.busy.release()

    def result(self, success, message):
        log = self.node.get_logger()
        if success:
            log.info(message)
        else:
            log.error(message)
        return PickPlace.Result(success=success, message=message)

    def close(self, executor):
        """Stop a running goal (its motion is cancelled) and wait until it has stopped."""
        self.closing = True
        end = time.monotonic() + CLOSE_TIMEOUT_S
        while self.busy.locked() and time.monotonic() < end:
            executor.spin_once(timeout_sec=0.1)


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--config', help='configuration file (default: config/montrac_cycle.yaml '
                                         'of this package)')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    try:
        config = load_config(args.config)
    except (OSError, ValueError) as error:
        parser.error(f'configuration: {error}')

    # Ctrl+C, and the SIGTERM that ros2 launch sends after it, are handled here, so that a running
    # goal can still cancel its motion through ROS before the node stops.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    server_node = rclpy.create_node('pick_place_server')
    cell_node = rclpy.create_node('pick_place_cell')
    server = PickPlaceServer(server_node, Cell(cell_node, config), config)
    executor = MultiThreadedExecutor()
    executor.add_node(server_node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.2)
    except KeyboardInterrupt:
        server_node.get_logger().info('Stopping: a running goal cancels its motion first.')
        server.close(executor)
    finally:
        executor.shutdown()
        server_node.destroy_node()
        cell_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
