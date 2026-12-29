#!/usr/bin/env python3
"""Short harbor runs: orient planar rf2o increments with measured yaw rate."""
from collections import deque
from math import atan2, cos, isfinite, sin
import signal

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu


def seconds(msg):
    stamp = msg.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


class GyroOdom(Node):
    def __init__(self):
        super().__init__('port_rf2o')
        output_topic = self.declare_parameter('output_topic', 'odom').value
        self.output = self.create_publisher(Odometry, output_topic, 5)
        self.create_subscription(Imu, 'imu', self.gyro, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom_rf2o', self.laser, qos_profile_sensor_data)
        self.history = deque(maxlen=200)
        self.pending = deque(maxlen=10)
        self.previous = None
        self.x = self.y = 0.
        self.invalid = False

    def gyro(self, msg):
        # Harbor spawn is level at yaw zero. Never read absolute IMU orientation.
        t, w = seconds(msg), msg.angular_velocity.z
        if self.invalid or not isfinite(w):
            return
        yaw = 0.
        if self.history:
            last, rate, yaw = self.history[-1]
            if t <= last:
                return
            if t-last > .2 and self.previous is not None:
                # Heading is unobservable over an extended gap. Stop feeding EV.
                self.invalid = True
                self.get_logger().error('Gyro stream interrupted. Restart harbor localization.')
                return
            yaw += .5*(rate+w)*(t-last)
        self.history.append((t, w, yaw))
        self.flush()

    def laser(self, msg):
        if not self.invalid:
            self.pending.append(msg)
            self.flush()

    def flush(self):
        while self.pending and len(self.history) >= 2:
            t = seconds(self.pending[0])
            if t > self.history[-1][0]:
                return
            msg = self.pending.popleft()
            if t < self.history[0][0] or (self.previous and t <= self.previous[0]):
                continue
            # Interpolate integrated heading at scan acquisition, not callback time.
            while len(self.history) > 2 and self.history[1][0] < t:
                self.history.popleft()
            a, _, ya = self.history[0]
            b, _, yb = self.history[1]
            yaw = ya + (yb-ya)*(t-a)/(b-a)
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            if not all(map(isfinite, (p.x, p.y, q.x, q.y, q.z, q.w,
                                      msg.twist.twist.linear.x, msg.twist.twist.linear.y))):
                continue
            raw = atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            if self.previous:
                _, x, y, offset = self.previous
                dx, dy = p.x-x, p.y-y
                # The translation increment is expressed in the preceding scan frame.
                self.x += cos(offset)*dx - sin(offset)*dy
                self.y += sin(offset)*dx + cos(offset)*dy
            self.previous = (t, p.x, p.y, yaw-raw)
            p.x, p.y = self.x, self.y
            q.x = q.y = 0.
            q.z, q.w = sin(yaw/2), cos(yaw/2)
            msg.twist.twist.angular.z = self.history[1][1]
            self.output.publish(msg)


if __name__ == '__main__':
    stopping = False

    def stop(*_):
        global stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GyroOdom()
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
