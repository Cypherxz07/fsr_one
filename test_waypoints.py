#!/usr/bin/env python3
"""Send the robot to named poses and report how close it actually got.

Usage:
    python3 test_waypoints.py serving_poses.yaml table_1 table_2 home

Set the robot's initial pose in RViz (2D Pose Estimate) before running.
Written for Nav2 Humble's nav2_simple_commander. Check the API against your install.
"""
import math
import sys

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from tf2_ros import Buffer, TransformListener


def make_pose(navigator, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1

    with open(sys.argv[1]) as f:
        data = yaml.safe_load(f)
    poses = {'home': data['home'], **data['tables']}

    names = sys.argv[2:]
    unknown = [n for n in names if n not in poses]
    if unknown:
        print(f'Unknown poses: {unknown}. Available: {list(poses)}')
        return 1

    rclpy.init()
    navigator = BasicNavigator()
    tf_buffer = Buffer()
    TransformListener(tf_buffer, navigator)

    # Pass localizer='robot_localization' (or similar) if you don't use AMCL
    navigator.waitUntilNav2Active()

    for name in names:
        p = poses[name]
        print(f'\n--- Going to {name}: x={p["x"]} y={p["y"]} yaw={p["yaw"]} ---')
        navigator.goToPose(make_pose(navigator, p['x'], p['y'], p['yaw']))

        last_print = 0.0
        while not navigator.isTaskComplete():
            feedback = navigator.getFeedback()
            now = navigator.get_clock().now().nanoseconds / 1e9
            if feedback and now - last_print > 2.0:
                print(f'  distance remaining: {feedback.distance_remaining:.2f} m')
                last_print = now

        result = navigator.getResult()
        if result != TaskResult.SUCCEEDED:
            print(f'  Navigation to {name} ended with: {result}')
            break

        # Compare where the robot really is with where it was told to go
        rclpy.spin_once(navigator, timeout_sec=0.5)
        try:
            t = tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            dx = t.transform.translation.x - p['x']
            dy = t.transform.translation.y - p['y']
            dyaw = angle_diff(yaw_of(t.transform.rotation), p['yaw'])
            print(f'  Reached {name}: position error {math.hypot(dx, dy):.3f} m, '
                  f'heading error {math.degrees(dyaw):.1f} deg')
        except Exception as ex:  # TF lookup can fail for several reasons
            print(f'  Reached {name}, but could not read the final pose: {ex}')

    navigator.lifecycleShutdown()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
