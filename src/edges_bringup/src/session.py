#!/usr/bin/env python3
"""Guard the ROS domain and route RViz's real Nav2 goals to the action server."""

import json
import math
import signal
import sys
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def check_domain(node):
    # Allow DDS discovery, including nodes from older standalone launches.
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        occupied = set(node.get_node_names()) & {
            'amcl',
            'map_server',
            'bt_navigator',
            'controller_server',
            'planner_server',
            'ros_gz_bridge',
            'robot_state_publisher',
            'obstacle_avoidance_node',
            'edges_session',
            'slam_toolbox',
            'path_to_csv_recorder',
        }
        occupied.update(
            t
            for t in [
                '/clock',
                '/tf',
                '/tf_static',
                '/odom',
                '/cmd_vel',
                '/map',
                '/scan',
            ]
            if node.count_publishers(t)
        )
        if occupied:
            raise SystemExit(
                f'ROS domain in use by {sorted(occupied)}. Stop that stack or choose domain:=67.'
            )


class Session(Node):
    def __init__(self):
        super().__init__('edges_session')
        self.instructions = self.create_publisher(String, '/edges/instructions', LATCH)
        self.targets = self.create_publisher(String, '/edges/accepted_goal', LATCH)
        self.action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.create_subscription(PoseStamped, '/edges/rviz_goal', self.send, 1)
        self.inputs = set()
        self.create_subscription(
            OccupancyGrid, '/map', lambda _: self.inputs.add('map'), LATCH
        )
        self.create_subscription(
            LaserScan,
            '/scan',
            lambda _: self.inputs.add('scan'),
            qos_profile_sensor_data,
        )
        self.lifecycle_clients = {
            k: self.create_client(GetState, '/' + k + '/get_state')
            for k in (
                'amcl',
                'map_server',
                'controller_server',
                'planner_server',
                'behavior_server',
                'bt_navigator',
                'velocity_smoother',
                'collision_monitor',
                'docking_server',
            )
        }
        self.pending = {}
        self.active = set()
        self.ready = self.busy = self.prompted = False
        self.create_timer(
            1.0, self.check, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def tell(self, text):
        self.get_logger().info(text)
        self.instructions.publish(String(data=text))

    def check(self):
        for key, client in self.lifecycle_clients.items():
            if key in self.pending:
                future = self.pending[key]
                if not future.done():
                    continue
                del self.pending[key]
                if future.result().current_state.label == 'active':
                    self.active.add(key)
                else:
                    self.active.discard(key)
            if client.service_is_ready():
                self.pending[key] = client.call_async(GetState.Request())
            else:
                self.active.discard(key)
        if (
            not self.prompted
            and len(self.inputs) == 2
            and self.get_clock().now().nanoseconds
            and {'map_server', 'amcl'} <= self.active
        ):
            self.prompted = True
            self.tell(
                'Set 2D Pose Estimate now at map (0, 0), pointing right. Wait for Nav2.'
            )
        ready = len(self.active) == len(self.lifecycle_clients) and self.action.server_is_ready()
        if ready and not self.ready:
            self.tell('Nav2 ready. Use Nav2 Goal on the map.')
        if self.ready and not ready:
            self.tell('Navigation unavailable. Waiting for active servers.')
        self.ready = ready

    def send(self, msg):
        if not self.ready or self.busy or msg.header.frame_id != 'map':
            self.get_logger().warning(
                'Goal ignored. Wait for Nav2 ready and previous goal completion.'
            )
            return
        self.busy = True
        goal = NavigateToPose.Goal()
        goal.pose = msg
        future = self.action.send_goal_async(goal)
        future.add_done_callback(lambda f: self.accept(f.result(), msg.pose))

    def accept(self, handle, pose):
        if not handle.accepted:
            self.busy = False
            self.tell('Goal rejected. Choose a reachable Nav2 Goal.')
            return
        q = pose.orientation
        data = dict(
            uuid=bytes(handle.goal_id.uuid).hex(),
            frame='map',
            x=pose.position.x,
            y=pose.position.y,
            yaw=2 * math.atan2(q.z, q.w),
        )
        self.targets.publish(String(data=json.dumps(data)))
        self.tell(f'Navigating to ({data["x"]:.2f}, {data["y"]:.2f})')
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.result)

    def result(self, future):
        result = future.result()
        self.busy = False
        state = (
            'SUCCEEDED' if result.status == GoalStatus.STATUS_SUCCEEDED else 'Stopped'
        )
        self.tell(
            f'{state} status={result.status} error_code={result.result.error_code}. Use Nav2 Goal again.'
        )


if __name__ == '__main__':
    # Do not invalidate a ROS context while a DDS callback is taking a message.
    stopping = False

    def request_stop(*_):
        global stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    preflight = '--check' in sys.argv
    node = rclpy.create_node('edges_preflight') if preflight else Session()
    try:
        if preflight:
            check_domain(node)
        else:
            while rclpy.ok() and not stopping:
                rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
