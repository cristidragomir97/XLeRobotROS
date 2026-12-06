#!/usr/bin/env python3
"""Verify measured arrivals and cancellation with a live sensor-generated map."""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.time import Time

from check_runtime import Check, angle, xyz


def goal_ahead(pose, distance):
    quat = pose.rotation
    yaw = math.atan2(2 * (quat.w * quat.z + quat.x * quat.y), 1 - 2 * (quat.y * quat.y + quat.z * quat.z))
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = pose.translation.x + distance * math.cos(yaw)
    goal.pose.pose.position.y = pose.translation.y + distance * math.sin(yaw)
    goal.pose.pose.orientation = quat
    return goal


def main():
    rclpy.init()
    node = Check()
    handle = None
    try:
        node.wait(lambda: set(node.messages) >= {'truth', 'map', 'odom'})
        node.wait(lambda: node.buffer.can_transform('map', 'base_footprint', Time()))
        pose = node.buffer.lookup_transform('map', 'base_footprint', Time()).transform
        client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        assert client.wait_for_server(timeout_sec=15.), 'Nav2 action server unavailable; launch nav:=true'
        for distance in (.45, .90):
            start = xyz(node.messages['truth'].pose.pose.position)
            goal = goal_ahead(pose, distance)
            handle = node.future(client.send_goal_async(goal))
            assert handle.accepted, 'Navigation goal rejected'
            outcome = node.future(handle.get_result_async(), 90)
            assert outcome.status == 4, outcome
            node.verify_stop()
            result = node.buffer.lookup_transform('map', 'base_footprint', Time()).transform
            moved = np.linalg.norm(xyz(node.messages['truth'].pose.pose.position) - start)
            assert moved > .25, f'Nav2 reported success without sufficient physical movement: {moved}'
            assert np.linalg.norm(xyz(result.translation) - xyz(goal.pose.pose.position)) < .1
            assert angle(result.rotation, goal.pose.pose.orientation) < .1
        print('PASS: two sensor-map goals, measured arrival and stationary dwell', flush=True)

        goal = goal_ahead(pose, 1.65)
        handle = node.future(client.send_goal_async(goal))
        assert handle.accepted
        node.wait(lambda: np.linalg.norm(xyz(node.messages['truth'].twist.twist.linear)) > .10, 15.)
        assert node.future(handle.cancel_goal_async(), 5.).goals_canceling
        assert node.future(handle.get_result_async(), 10.).status == 5
        node.verify_stop()
        print('PASS: cancelled Nav2 motion and verified stationary dwell', flush=True)
    finally:
        if handle is not None and handle.status not in (4, 5, 6):
            node.future(handle.cancel_goal_async(), 5.)
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
