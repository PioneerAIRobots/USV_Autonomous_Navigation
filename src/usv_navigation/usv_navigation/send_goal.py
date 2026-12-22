#!/usr/bin/env python3
"""Send a goal to the USV from the command line.

  ros2 run usv_navigation send_goal 120 -15           # local x y (metres, odom/map frame)
  ros2 run usv_navigation send_goal --gps 36.6605 -121.8785
"""
import argparse
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import NavSatFix


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('coords', nargs=2, type=float, help='x y in metres, or lat lon with --gps')
    ap.add_argument('--gps', action='store_true', help='coordinates are latitude longitude')
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('usv_send_goal')
    if args.gps:
        pub = node.create_publisher(NavSatFix, '/usv/gps_goal', 10)
        msg = NavSatFix()
        msg.header.frame_id = 'gps'
        msg.latitude, msg.longitude = args.coords
    else:
        pub = node.create_publisher(PoseStamped, '/goal_pose', 10)
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y = args.coords
        msg.pose.orientation.w = 1.0
    # Wait for the navigator to be discovered so the single message is not lost.
    deadline = time.time() + 5.0
    while pub.get_subscription_count() == 0 and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    # Discovery is two-sided: repeat a few times so the subscriber has matched us too.
    # Goals replace the mission, so duplicates are harmless.
    for _ in range(3):
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.4)
    node.get_logger().info(f'goal sent: {args.coords} ({"lat/lon" if args.gps else "x/y"})')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
