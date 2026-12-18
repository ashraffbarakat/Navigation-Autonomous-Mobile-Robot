#!/usr/bin/env python3

import csv
import math
from pathlib import Path
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from turtlesim.msg import Pose
from turtlesim.srv import SetPen, TeleportAbsolute


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def path_error(point, path):
    """Distance to the nearest segment in the scaled reference."""
    x, y = point
    best = math.inf
    for a, b in zip(path, path[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        u = ((x - a[0]) * dx + (y - a[1]) * dy) / max(1e-15, dx * dx + dy * dy)
        u = min(1.0, max(0.0, u))
        best = min(best, math.hypot(x - a[0] - u * dx, y - a[1] - u * dy))
    return best


class TurtlesimPlayer(Node):
    def __init__(self):
        super().__init__('turtlesim_player')

        self.declare_parameter('csv_file', str(Path.home() / 'modeling_ws/path.csv'))

        self.pose = None
        self.pose_time = 0.0
        self.index = 0
        self.finished = False

        # Required publisher
        self.publisher = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)

        # Required subscriber
        self.subscription = self.create_subscription(
            Pose, '/turtle1/pose', self.pose_callback, 10
        )

        self.teleport = self.create_client(
            TeleportAbsolute, '/turtle1/teleport_absolute'
        )

        self.pen = self.create_client(SetPen, '/turtle1/set_pen')

        self.path = self.load_path()
        self.start_time = None

    def load_path(self):

        filename = self.get_parameter('csv_file').value

        with open(filename, newline='') as f:
            rows = list(csv.DictReader(f))

        previous = -1.0
        for row in rows:
            t, x, y, angle = (float(row[k]) for k in ('elapsed_time', 'x', 'y', 'yaw'))
            if not all(map(math.isfinite, (t, x, y, angle))) or t <= previous or t < 0:
                raise ValueError('Invalid coordinates or non-increasing time')
            previous = t

        # Skip the first 5 seconds
        rows = [row for row in rows if float(row['elapsed_time']) >= 5.0]

        if len(rows) < 2:
            raise ValueError('Not enough recorded path data')

        xs = [float(r['x']) for r in rows]
        ys = [float(r['y']) for r in rows]

        span = max(max(xs) - min(xs), max(ys) - min(ys), 0.01)

        # Scale the trajectory to fit Turtlesim
        scale = min(5.0, 8.0 / span)

        cx = (max(xs) + min(xs)) / 2
        cy = (max(ys) + min(ys)) / 2

        points = [
            (
                5.5 + scale * (float(r['x']) - cx),
                5.5 + scale * (float(r['y']) - cy),
                float(r['yaw']),
            )
            for r in rows
        ]

        self.reference = points
        self.observed = []
        if not all(1 <= x <= 10 and 1 <= y <= 10 for x, y, _ in points):
            raise ValueError('Scaled trajectory outside safe bounds')
        # Remove unnecessarily close waypoints
        path = [points[0]]

        for p in points[1:]:
            if math.hypot(p[0] - path[-1][0], p[1] - path[-1][1]) >= 0.12:
                path.append(p)

        path.append(points[-1])

        self.get_logger().info(f'Loaded {len(rows)} samples')
        self.get_logger().info(f'Waypoints: {len(path)}, Scale: {scale:.2f}')

        return path

    def call_service(self, client, request):

        if not client.wait_for_service(timeout_sec=20.0):
            raise RuntimeError(f'Turtlesim service unavailable: {client.srv_name}')

        future = client.call_async(request)

        rclpy.spin_until_future_complete(self, future, timeout_sec=20.0)

        if not future.done() or future.result() is None:
            raise RuntimeError('Turtlesim service failed')

    def prepare(self):

        # Disable pen before moving to the starting point
        req = SetPen.Request()
        req.off = 1

        self.call_service(self.pen, req)

        x, y, yaw = self.path[0]

        req = TeleportAbsolute.Request()
        req.x = x
        req.y = y
        req.theta = yaw

        self.call_service(self.teleport, req)

        # Enable pen for trajectory drawing
        req = SetPen.Request()
        req.r = 0
        req.g = 255
        req.b = 100
        req.width = 3
        req.off = 0

        self.call_service(self.pen, req)

        # Wait 5 seconds before replay
        self.publisher.publish(Twist())
        self.start_time = time.monotonic() + 5.0
        self.timer = self.create_timer(0.05, self.control)

        self.get_logger().info('Replay starts in 5 seconds')

    def pose_callback(self, msg):
        self.pose = msg
        self.pose_time = time.monotonic()
        if self.start_time and self.pose_time >= self.start_time and not self.finished:
            self.observed.append((msg.x, msg.y))

    def control(self):

        cmd = Twist()
        now = time.monotonic()
        if now > self.start_time + 5 and now - self.pose_time > 5:
            raise RuntimeError('Turtle pose unavailable')
        if now > self.start_time + 20 + len(self.path) * 5:
            raise RuntimeError('Replay timeout')
        if self.pose and not (0.3 < self.pose.x < 10.7 and 0.3 < self.pose.y < 10.7):
            raise RuntimeError('Turtle outside safe margins')

        if (
            self.finished
            or not self.observed
            or self.pose is None
            or time.monotonic() < self.start_time
            or time.monotonic() - self.pose_time > 0.5
        ):
            self.publisher.publish(cmd)
            return

        tx, ty, tyaw = self.path[self.index]

        dx = tx - self.pose.x
        dy = ty - self.pose.y

        distance = math.hypot(dx, dy)
        last_point = self.index == len(self.path) - 1

        if distance < 0.08:
            if not last_point:
                self.index += 1
                return

            # Correct final orientation
            error = wrap(tyaw - self.pose.theta)

            if abs(error) < 0.05:
                self.finished = True
                self.publisher.publish(Twist())

                errors = [path_error(p, self.reference) for p in self.observed]
                rms = math.sqrt(sum(e * e for e in errors) / len(errors))
                coverage = max(path_error(p[:2], self.observed) for p in self.reference)
                self.get_logger().info(
                    f'Trajectory replay completed! poses={len(errors)} '
                    f'RMS={rms:.5f} max={max(errors):.5f} reverse_max={coverage:.5f} '
                    f'endpoint={distance:.5f} yaw_error={abs(error):.5f} rad '
                    f'duration={now - self.start_time:.2f} s'
                )
                return

            cmd.angular.z = max(-1.5, min(1.5, 3.0 * error))

        else:
            target_angle = math.atan2(dy, dx)

            error = wrap(target_angle - self.pose.theta)

            # Closed-loop motion controller
            cmd.linear.x = min(1.5, max(0.25, 3.0 * distance)) * max(
                0.0, math.cos(error)
            )

            cmd.angular.z = max(-3.0, min(3.0, 5.0 * error))

        self.publisher.publish(cmd)


def main(args=None):

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None

    try:
        node = TurtlesimPlayer()
        node.prepare()
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.2)

    except (OSError, ValueError, TypeError, KeyError, csv.Error, RuntimeError) as exc:
        raise SystemExit(f'Replay failed: {exc}')

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        if node is not None:
            if rclpy.ok():
                node.publisher.publish(Twist())

            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
