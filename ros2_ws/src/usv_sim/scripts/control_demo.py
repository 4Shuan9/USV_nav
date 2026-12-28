#!/usr/bin/python3
"""Optional repeatable Twist source for the two marked lanes in survey_pair."""
import math
from functools import partial

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray

BOATS = ('catamaran_750', 'monohull_750')


def reference(t, side, x, y, yaw):
    # Return to the same lane every cycle. No obstacle planner is involved.
    if t < 5:
        target, speed, label = 1.24, .46, 'Forward'
    elif t < 12:
        target, speed = x, 0.
        angle = side * (1.1 if t < 8.5 else 0.)
        return 0., max(-.68, min(.68, 1.9*(angle-yaw))), 'Pivot'
    elif t < 18:
        target, speed, label = -.43, .38, 'Reverse'
    else:
        target, speed, label = 0., .26, 'Return'
    u = max(-speed, min(speed, 1.15*(target-x)))
    correction = (side*.55-y)*max(-1., min(1., u/.15))
    r = max(-.5, min(.5, 1.7*(correction-yaw)))
    return u, r, label


class Demo(Node):
    def __init__(self):
        super().__init__('usv_control_demo')
        self.commands = {}
        self.state = {}
        self.start = None
        for boat in BOATS:
            self.commands[boat] = self.create_publisher(Twist, f'/{boat}/cmd_vel', 1)
            self.create_subscription(Odometry, f'/{boat}/odom',
                                     partial(self.observe, boat), qos_profile_sensor_data)
        self.display = self.create_publisher(MarkerArray, '/usv/boats',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(.05, self.update)

    def observe(self, boat, msg):
        stamp = msg.header.stamp
        self.state[boat] = (stamp.sec+stamp.nanosec*1e-9, msg)

    def update(self):
        now = self.get_clock().now().nanoseconds*1e-9
        if any(b not in self.state or not -.05 <= now-self.state[b][0] <= .2 for b in BOATS):
            self.start = None
            for pub in self.commands.values():
                pub.publish(Twist())
            return
        if self.start is None:
            self.start = now
        markers = MarkerArray()
        for i, boat in enumerate(BOATS):
            side = 1-2*i
            msg = self.state[boat][1]
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            dt = now-self.start-2-i*.7
            cmd = Twist()
            label = 'Ready'
            if dt >= 0:
                cmd.linear.x, cmd.angular.z, label = reference(dt % 23, side, p.x, p.y, yaw)
            self.commands[boat].publish(cmd)
            marker = Marker()
            marker.ns, marker.id, marker.type = 'control', i, Marker.TEXT_VIEW_FACING
            marker.header.frame_id = 'odom'
            marker.pose.orientation.w = 1.
            marker.pose.position.x = .45
            marker.pose.position.y = side*2.52
            marker.scale.z = .135
            marker.color.a = 1.
            marker.color.r, marker.color.g, marker.color.b = (
                (.18,.88,.87) if i == 0 else (1.,.62,.22))
            marker.lifetime.nanosec = 500000000
            v = msg.twist.twist
            marker.text = f'{label}\n{v.linear.x:+.2f}m/s|{v.angular.z:+.2f}rad/s'
            markers.markers.append(marker)
        self.display.publish(markers)


if __name__ == '__main__':
    rclpy.init()
    node = Demo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
