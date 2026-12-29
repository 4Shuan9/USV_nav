#!/usr/bin/env python3
"""Gate harbor navigation on live inputs and transforms, bounded by wall time."""
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def main():
    rclpy.init()
    node = rclpy.create_node('port_ready')
    base = node.get_namespace().strip('/') + '/base_link'
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    headers = {}

    def listen(key):
        return lambda msg: headers.update({key: msg.header})

    for topic, cls in [('odom', Odometry), ('scan', LaserScan)]:
        node.create_subscription(cls, topic, listen(topic), qos_profile_sensor_data)
    deadline = time.monotonic() + 60
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            now = node.get_clock().now().nanoseconds
            if not now or len(headers) < 2 or any(
                    not -50_000_000 <= now-rclpy.time.Time.from_msg(h.stamp).nanoseconds < 500_000_000
                    for h in headers.values()):
                continue
            if (buffer.can_transform('odom', base, rclpy.time.Time()) and
                    buffer.can_transform(base, headers['scan'].frame_id, rclpy.time.Time())):
                node.get_logger().info('Harbor scan, odometry and TF ready')
                return 0
        node.get_logger().error('Navigation blocked: missing fresh scan, odometry or TF')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
