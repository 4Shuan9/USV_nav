#!/usr/bin/env python3
"""Route PX4 simulator actuator outputs to the two native Gazebo thrusters."""
import signal
import threading
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Twist
from gz.msgs10.actuators_pb2 import Actuators
from gz.msgs10.double_pb2 import Double
from gz.transport13 import Node as GazeboNode
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleCommand, VehicleLocalPosition, VehicleStatus
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data


class PortIO(Node):
    def __init__(self):
        super().__init__('port_px4_io')
        boat = self.get_namespace().strip('/')
        if not boat:
            raise ValueError('A boat namespace is required')
        model = ET.parse(self.declare_parameter('model_file', '').value)
        self.limit = float(model.findtext('model/plugin[reverse_ratio]/limit'))
        self.transport = GazeboNode()
        self.outputs = [
            self.transport.advertise(f'/model/{boat}/joint/motor_{side}_joint/cmd_thrust', Double)
            for side in ('port', 'stbd')
        ]
        self.lock = threading.Lock()
        self.actuators = ()
        self.output_stamp = None
        self.last_odom = None
        self.status = None
        self.last_status = None
        self.indoor = self.declare_parameter('indoor', False).value
        self.position_valid = False
        self.last_position = None
        self.last_rf2o = None
        if self.indoor:
            self.create_subscription(Odometry, 'odom_rf2o', self.on_rf2o, qos_profile_sensor_data)
        self.armed_once = False
        self.last_arm_request = 0.
        prefix = '/port_sitl/fmu'
        self.arm = self.create_publisher(VehicleCommand, prefix+'/in/vehicle_command', 10)
        self.create_subscription(VehicleStatus, prefix+'/out/vehicle_status_v1',
                                 self.on_status, qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, prefix+'/out/vehicle_local_position',
                                 self.on_position, qos_profile_sensor_data)
        self.last_command = None
        self.transport.subscribe(Actuators, f'/{boat}/command/motor_speed', self.on_actuators)
        self.odom = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(Odometry, 'px4_odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, 'guarded_cmd_vel', self.on_command, 10)
        self.create_timer(.04, self.tick)

    def on_status(self, msg):
        self.status = msg
        self.last_status = self.get_clock().now()
        self.armed_once |= msg.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def on_rf2o(self, msg):
        self.last_rf2o = rclpy.time.Time.from_msg(msg.header.stamp)

    def on_position(self, msg):
        self.last_position = self.get_clock().now()
        self.position_valid = msg.xy_valid and msg.v_xy_valid and (self.indoor or msg.xy_global)

    def arm_when_ready(self):
        # The hardware bridge stops its startup retries on entering Offboard.
        # GPS can become valid later in SITL. Retry a normal arm, never force it.
        stamp = self.get_clock().now().nanoseconds * 1e-9
        if (self.armed_once or not self.position_valid or self.status is None
                or self.status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD
                or stamp-self.last_arm_request < 2.):
            return
        self.last_arm_request = stamp
        self.arm.publish(VehicleCommand(
            timestamp=self.get_clock().now().nanoseconds//1000, param1=1.,
            command=VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            target_system=1, target_component=1, source_system=1, source_component=1,
            from_external=True))

    def on_actuators(self, msg):
        with self.lock:
            self.actuators = tuple(msg.velocity)
            self.output_stamp = self.get_clock().now()

    def on_odom(self, msg):
        self.last_odom = self.get_clock().now()
        msg.child_frame_id = self.get_namespace().strip('/') + '/base_link'
        self.odom.publish(msg)

    def on_command(self, _msg):
        self.last_command = self.get_clock().now()

    def tick(self):
        now = self.get_clock().now()

        def fresh(stamp, limit):
            return stamp is not None and 0 <= (now-stamp).nanoseconds < limit

        located = (fresh(self.last_status, 1_500_000_000) and self.position_valid and fresh(self.last_position, 500_000_000)
                   and (not self.indoor or fresh(self.last_rf2o, 500_000_000)))
        if located:
            self.arm_when_ready()
        enabled = located and fresh(self.last_command, 500_000_000) and fresh(self.last_odom, 500_000_000)
        with self.lock:
            armed = (self.status is not None and self.position_valid
                     and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                     and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED)
            values = self.actuators if enabled and armed and fresh(self.output_stamp, 250_000_000) else ()
        # Forward only complete, valid actuator pairs from PX4. No hull overrides.
        thrust = [0., 0.]
        if len(values) >= 2 and all(100 <= raw <= 1000 for raw in values[:2]):
            thrust = [self.limit * (raw-550.)/450. for raw in values[:2]]
        for output, command in zip(self.outputs, thrust):
            output.publish(Double(data=command))


if __name__ == '__main__':
    # Finish the current DDS callback before dismantling ROS and Gazebo I/O.
    stopping = False

    def request_stop(_signum, _frame):
        global stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PortIO()
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        for output in node.outputs:
            output.publish(Double(data=0.))
        node.destroy_node()
        rclpy.try_shutdown()
