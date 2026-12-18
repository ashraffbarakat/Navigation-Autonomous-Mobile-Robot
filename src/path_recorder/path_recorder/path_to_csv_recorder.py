#!/usr/bin/env python3

import csv
import math
from pathlib import Path
import signal

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions


class PathRecorder(Node):
    def __init__(self):
        super().__init__('path_to_csv_recorder')

        self.latest_odom = None
        self.start_time = None
        self.last_stamp = None

        self.declare_parameter('recording_rate', 10.0)
        self.declare_parameter(
            'output_file', str(Path.home() / 'modeling_ws/mission.csv')
        )

        rate = self.get_parameter('recording_rate').value
        path = Path(self.get_parameter('output_file').value)

        if not math.isfinite(rate) or rate <= 0:
            raise ValueError('recording_rate must be positive')
        if not self.get_parameter('use_sim_time').value:
            raise ValueError('Set use_sim_time:=true for Gazebo')
        path.parent.mkdir(parents=True, exist_ok=True)

        self.csv_file = path.open('x', newline='')
        self.writer = csv.writer(self.csv_file)

        self.writer.writerow(
            [
                'timestamp',
                'elapsed_time',
                'x',
                'y',
                'yaw',
                'linear_velocity',
                'angular_velocity',
            ]
        )
        self.csv_file.flush()

        # Odometry subscriber
        self.subscription = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos_profile_sensor_data
        )

        # Periodic recording timer
        self.timer = self.create_timer(1.0 / rate, self.record_pose)

        self.get_logger().info(f'Recording started: {path}')

    def odom_callback(self, msg):
        self.latest_odom = msg

    def record_pose(self):

        if self.latest_odom is None:
            return

        msg = self.latest_odom

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        if stamp <= 0 or not -0.1 <= age <= 0.5:
            return
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return

        position = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y**2 + q.z**2))

        if self.start_time is None:
            self.start_time = stamp

        elapsed_time = stamp - self.start_time

        self.writer.writerow(
            [
                round(stamp, 6),
                round(elapsed_time, 6),
                position.x,
                position.y,
                yaw,
                msg.twist.twist.linear.x,
                msg.twist.twist.angular.z,
            ]
        )

        self.csv_file.flush()
        self.last_stamp = stamp

    def close_file(self):
        self.csv_file.close()


def main(args=None):
    # Finish any in-flight DDS callback before closing the file and ROS context.
    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = PathRecorder()
    except (ValueError, OSError) as exc:
        rclpy.try_shutdown()
        raise SystemExit(str(exc))
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.2)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        try:
            node.close_file()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
