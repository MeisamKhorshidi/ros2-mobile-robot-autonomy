"""Publish a simulation-time AMCL pose after a verified Gazebo reposition."""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.parameter import Parameter


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--x", type=float, required=True)
    parser.add_argument("--y", type=float, required=True)
    parser.add_argument("--yaw", type=float, required=True, help="Radians in map frame")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Node("initialize_robot_pose", parameter_overrides=[
        Parameter("use_sim_time", value=True)
    ])
    try:
        pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        deadline = time.monotonic() + 10
        while node.get_clock().now().nanoseconds == 0 or pub.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise RuntimeError("Simulation clock or AMCL unavailable")
            rclpy.spin_once(node, timeout_sec=0.1)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x = args.x
        msg.pose.pose.position.y = args.y
        msg.pose.pose.orientation.z = math.sin(args.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(args.yaw / 2)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        pub.publish(msg)
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.get_logger().info("AMCL initial pose published; verify scan alignment before motion")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
