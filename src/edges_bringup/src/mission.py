#!/usr/bin/env python3
"""Send sequential map goals and advertise only accepted targets."""

import json
import math
import sys

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String


def main():
    values = list(map(float, remove_ros_args(sys.argv)[1:]))
    if not values or len(values) % 3 or not all(map(math.isfinite, values)):
        raise SystemExit('Supply x y yaw (metres, radians) for each goal')
    rclpy.init()
    node = rclpy.create_node('edges_mission')
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    publisher = node.create_publisher(
        String,
        '/edges/accepted_goal',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    try:
        if not client.wait_for_server(timeout_sec=60):
            raise SystemExit('NavigateToPose unavailable')
        for x, y, yaw in zip(*[iter(values)] * 3):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x = x
            goal.pose.pose.position.y = y
            goal.pose.pose.orientation.z = math.sin(yaw / 2)
            goal.pose.pose.orientation.w = math.cos(yaw / 2)
            future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, future)
            handle = future.result()
            if not handle.accepted:
                raise SystemExit('Goal rejected')
            data = json.dumps(
                dict(
                    uuid=bytes(handle.goal_id.uuid).hex(),
                    frame='map',
                    x=x,
                    y=y,
                    yaw=yaw,
                )
            )
            publisher.publish(String(data=data))
            print('Accepted', data, flush=True)
            result = handle.get_result_async()
            rclpy.spin_until_future_complete(node, result)
            status = result.result().status
            print('Result', status, result.result().result, flush=True)
            if status != GoalStatus.STATUS_SUCCEEDED:
                raise SystemExit('Navigation failed')
            print('SUCCEEDED', flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
