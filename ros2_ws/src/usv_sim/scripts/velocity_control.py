#!/usr/bin/python3
"""Surge and yaw-rate PI control for the B+ differential thrust models."""
import math
import signal
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64


def clamp(x, lo, hi):
    return min(hi, max(lo, x))


class Drive:
    def __init__(self, path):
        model = ET.parse(path).find('model')
        def offset(side):
            link = model.find(f"link[@name='motor_{side}_link']")
            return float(link.findtext('pose').split()[1])
        self.span = offset('port') - offset('stbd')
        motor = model.find('plugin[reverse_ratio]')
        self.limit, self.dead, self.reverse = (
            float(motor.findtext(k)) for k in ('limit', 'deadband', 'reverse_ratio'))
        hydro = model.find('plugin[xU]')
        self.drag = [-float(hydro.findtext(k)) for k in ('xU', 'xUabsU', 'nR', 'nRabsR')]
        body = model.find("link[@name='base_link']/inertial")
        mass = sum(float(link.findtext('inertial/mass')) for link in model.findall('link'))
        self.mass = mass + float(body.findtext('fluid_added_mass/xx'))
        self.inertia = float(body.findtext('inertia/izz')) + float(body.findtext('fluid_added_mass/rr'))
        self.max_ix = .4*self.limit
        self.max_ir = .2*self.limit*self.span
        self.reset()

    def reset(self):
        self.ix = self.ir = 0.

    def command(self, force):
        # Invert the B+ deadband and weaker reverse thrust, once per propeller.
        if abs(force) < .005:
            return 0.
        mag = force if force > 0 else -force / self.reverse
        u = self.dead + (self.limit - self.dead) * mag / self.limit
        return math.copysign(min(self.limit, u), force)

    def step(self, u, r, measured_u, measured_r, dt):
        xu, xuu, nr, nrr = self.drag
        eu, er = u-measured_u, r-measured_r
        force = (xu + xuu*abs(u))*u + 2.8*self.mass*eu + self.ix
        moment = (nr + nrr*abs(r))*r + 3.4*self.inertia*er + self.ir
        # ENU/FLU: positive yaw means more thrust to starboard. Give yaw
        # priority, then fit common thrust inside both asymmetric limits.
        lo, hi = -self.limit*self.reverse, self.limit
        half = (hi-lo)/2
        diff = clamp(moment/self.span, -half, half)
        common = clamp(force/2, lo+abs(diff), hi-abs(diff))
        # Integrate only when the error does not push further into saturation.
        if (force-2*common)*eu <= 1e-9:
            self.ix = clamp(self.ix + dt*1.6*self.mass*eu, -self.max_ix, self.max_ix)
        if (moment-self.span*diff)*er <= 1e-9:
            self.ir = clamp(self.ir + dt*3.2*self.inertia*er, -self.max_ir, self.max_ir)
        return self.command(common-diff), self.command(common+diff)


class VelocityController(Node):
    def __init__(self):
        super().__init__('velocity_control')
        boat = self.get_namespace().strip('/')
        share = Path(get_package_share_directory('usv_sim'))
        default = str(share/'models'/boat/'model.sdf')
        self.drive = Drive(self.declare_parameter('model_file', default).value)
        self.targets = None
        self.feedback = None
        self.last = None
        self.outputs = [self.create_publisher(
            Float64, f'/model/{boat}/joint/motor_{side}_joint/cmd_thrust', 1)
            for side in ('port', 'stbd')]
        self.create_subscription(Twist, 'cmd_vel', self.command, 1)
        self.create_subscription(Odometry, 'odom', self.observe, qos_profile_sensor_data)
        self.create_timer(.02, self.tick)

    def seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def command(self, msg):
        u, r = msg.linear.x, msg.angular.z
        if u == 0 and r == 0:
            self.targets = None
            return
        self.targets = ((self.seconds(), clamp(u, -.5, .75), clamp(r, -.85, .85))
                        if math.isfinite(u) and math.isfinite(r) else None)

    def observe(self, msg):
        stamp = msg.header.stamp
        u, r = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        self.feedback = ((stamp.sec + stamp.nanosec*1e-9, u, r)
                         if math.isfinite(u) and math.isfinite(r) else None)

    def publish(self, forces):
        for pub, value in zip(self.outputs, forces):
            pub.publish(Float64(data=value))

    def tick(self):
        now = self.seconds()
        dt = now-self.last if self.last is not None else .02
        self.last = now
        if not 0 < dt <= .2:
            self.targets = self.feedback = None
        if (not self.targets or not self.feedback or
                not 0 <= now-self.targets[0] <= .5 or
                not -.05 <= now-self.feedback[0] <= .2):
            self.drive.reset()
            self.publish((0., 0.))
            return
        self.publish(self.drive.step(*self.targets[1:], *self.feedback[1:], dt))


if __name__ == '__main__':
    stopping = False

    def request_stop(_signum, _frame):
        global stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = VelocityController()
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        if rclpy.ok():
            node.publish((0., 0.))
        node.destroy_node()
        rclpy.try_shutdown()
