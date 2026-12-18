#!/usr/bin/env python3
"""Require live localization before starting Nav2."""

import signal

import rclpy
from rclpy.signals import SignalHandlerOptions
from tf2_ros import Buffer, TransformListener, TransformException

stopping = False


def request_stop(*_):
    global stopping
    stopping = True


signal.signal(signal.SIGINT, request_stop)
signal.signal(signal.SIGTERM, request_stop)
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
try:
    node = rclpy.create_node('wait_for_localization')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    while rclpy.ok() and not stopping:
        rclpy.spin_once(node, timeout_sec=0.2)
        try:
            tf = buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            now = node.get_clock().now().nanoseconds
            if (
                now
                and abs(now - rclpy.time.Time.from_msg(tf.header.stamp).nanoseconds)
                < 2e9
            ):
                node.get_logger().info(
                    f'Localization ready: {tf.transform.translation}'
                )
                break
        except TransformException:
            pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
