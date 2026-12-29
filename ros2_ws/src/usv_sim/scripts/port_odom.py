#!/usr/bin/env python3
"""Relay PX4 odometry to the active harbor vessel's /odom topic."""
import signal

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions


class PortOdom(Node):
    def __init__(self):
        super().__init__('port_odom')
        boat = self.get_namespace().strip('/')
        if not boat:
            raise ValueError('A boat namespace is required')
        self.child_frame = f'{boat}/base_link'
        self.odom = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(Odometry, 'px4_odom', self.on_odom, qos_profile_sensor_data)

    def on_odom(self, msg):
        msg.child_frame_id = self.child_frame
        self.odom.publish(msg)


if __name__ == '__main__':
    stopping = False

    def request_stop(_signum, _frame):
        global stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PortOdom()
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
