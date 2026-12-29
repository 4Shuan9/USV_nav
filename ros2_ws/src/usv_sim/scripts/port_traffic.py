#!/usr/bin/env python3
"""Port-only crossing aid using simulated traffic odometry (not lidar tracking)."""
import math
import signal
import rclpy
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray


def closest(x, y, vx, vy, horizon):
    speed2 = vx*vx + vy*vy
    t = min(horizon, max(0., -(x*vx + y*vy)/speed2)) if speed2 > .001 else 0.
    return math.hypot(x+t*vx, y+t*vy)


def lane(index, spec):
    """Paint the prescribed centerlines, not an obstacle layer or a global plan."""
    _, _, x, y, yaw, a, b = spec
    line = Marker()
    line.header.frame_id = 'odom'
    line.ns, line.id, line.type = 'traffic_routes', index, Marker.LINE_STRIP
    line.pose.position.x, line.pose.position.y = x, y
    line.pose.orientation.z = math.sin(yaw/2)
    line.pose.orientation.w = math.cos(yaw/2)
    line.scale.x = .065
    line.color.r, line.color.g, line.color.b, line.color.a = 1., .72, .2, .55
    for i in range(121):
        f = i/120.
        if index == 0:
            u, v = a*math.cos(math.tau*f), b*math.sin(math.tau*f)
        else:
            # Same lateral lane change as Patrol.cc, distance measured from T pier.
            t = min(1., max(0., (b*f-11.6)/4.6))
            u, v = -a*t*t*(3-2*t), -b*f
        line.points.append(Point(x=u, y=v, z=-.14))
    return line


class Traffic(Node):
    def __init__(self):
        super().__init__('port_traffic')
        self.radius = self.declare_parameter('radius', 1.18).value
        self.sizes = {}
        self.routes = []
        for i, name in enumerate(('patrol_speedboat', 'shuttle_cabin')):
            spec = self.declare_parameter(name, [0.]*7).value
            self.sizes[name] = spec[:2]
            self.routes.append(lane(i, spec))
        self.enabled = self.declare_parameter('enabled', True).value
        own_topic = self.declare_parameter('own_topic', 'odom').value
        self.tracks = {}
        self.hold = None
        for name in ['own', *self.sizes]:
            topic = own_topic if name == 'own' else f'/{name}/odom'
            self.create_subscription(Odometry, topic, lambda msg, k=name: self.observe(k, msg),
                                     qos_profile_sensor_data)
        self.out = self.create_publisher(Twist, 'guarded_cmd_vel', 1)
        self.create_subscription(Twist, 'cmd_vel', self.command, 1)
        self.overlay = self.create_publisher(MarkerArray, 'traffic', 1)
        self.create_timer(.1, self.draw)

    def observe(self, name, msg):
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec*1e-9
        pose = msg.pose.pose
        p = pose.position
        last = self.tracks.get(name)
        vx = vy = 0.
        # Prescribed Gazebo poses can have zero reported twist.
        if last and 0 < t-last[0] < .4:
            dt = t-last[0]
            alpha = dt/(dt+.10)
            vx = last[2]+alpha*((p.x-last[1].position.x)/dt-last[2])
            vy = last[3]+alpha*((p.y-last[1].position.y)/dt-last[3])
        self.tracks[name] = (t, pose, vx, vy)

    def conflict(self, cmd):
        now = self.get_clock().now().nanoseconds*1e-9
        if len(self.tracks) != 3 or any(not -.1 <= now-v[0] <= .45 for v in self.tracks.values()):
            return 'stale odometry'
        _, own, own_vx, own_vy = self.tracks['own']
        q = own.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        speed = cmd.linear.x
        if abs(speed) < .01:
            if abs(cmd.angular.z) < .01:
                return None
            for name, size in self.sizes.items():
                _, pose, vx, vy = self.tracks[name]
                gap = closest(pose.position.x-own.position.x, pose.position.y-own.position.y,
                              vx, vy, 1.5)
                if gap < self.radius + .5*math.hypot(*size) + .15:
                    return name
            return None
        # Account for coasting but do not invent a faster approach at low speed.
        along = own_vx*math.cos(yaw) + own_vy*math.sin(yaw)
        if along*speed > 0 and abs(along) > abs(speed):
            speed = along
        ux, uy = speed*math.cos(yaw), speed*math.sin(yaw)
        for name, size in self.sizes.items():
            _, pose, vx, vy = self.tracks[name]
            x, y = pose.position.x-own.position.x, pose.position.y-own.position.y
            if math.hypot(vx, vy) < .08 or x*ux+y*uy < 0:
                continue
            limit = self.radius + .5*math.hypot(*size) + (.45 if self.hold == name else .24)
            # Only brake if waiting is safer than crossing. Never stop in the lane
            # just because a vessel is closing from behind.
            moving = closest(x, y, vx-ux, vy-uy, 5.0)
            waiting = closest(x, y, vx, vy, 5.0)
            if moving < limit and waiting > moving+.08:
                return name
        return None

    def command(self, cmd):
        reason = self.conflict(cmd) if self.enabled else None
        if reason != self.hold:
            self.get_logger().info('Yield: '+reason if reason else 'Crossing clear')
            self.hold = reason
        # Forward only incoming commands. The existing propulsion watchdog still
        # stops the boat if the navigation stream or this process disappears.
        self.out.publish(Twist() if reason else cmd)

    def draw(self):
        markers = MarkerArray(markers=list(self.routes))
        for i, (name, size) in enumerate(self.sizes.items()):
            if name not in self.tracks:
                continue
            m = Marker()
            m.header.frame_id = 'odom'
            m.ns, m.id, m.type = 'port', i, Marker.CUBE
            stamp, pose, _, _ = self.tracks[name]
            if self.get_clock().now().nanoseconds*1e-9 - stamp > .45:
                continue
            m.pose = pose
            m.scale.x, m.scale.y, m.scale.z = *size, .12
            m.color.r, m.color.g, m.color.b, m.color.a = 1., .1 if self.hold == name else .72, .2, .8
            m.lifetime.nanosec = 500000000
            markers.markers.append(m)
        self.overlay.publish(markers)


if __name__ == '__main__':
    stopping = False

    def request_stop(_signum, _frame):
        global stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Traffic()
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
