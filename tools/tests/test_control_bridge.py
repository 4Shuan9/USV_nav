#!/usr/bin/env python3
"""Exercise the hardware velocity interface only on remapped loopback topics."""
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from px4_msgs.msg import TrajectorySetpoint, VehicleCommand, VehicleStatus
from rclpy.qos import qos_profile_sensor_data


def main():
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='103')
    rclpy.init()
    node = rclpy.create_node('test_control_bridge')
    topics = ['/cmd_vel', '/fmu/out/vehicle_status', '/fmu/in/vehicle_command',
              '/fmu/in/offboard_control_mode', '/fmu/in/trajectory_setpoint']
    root = '/test_usv_' + str(os.getpid())
    cmd = ['ros2', 'run', 'usv_core', 'cmd_vel_to_px4', '--ros-args']
    for topic in topics:
        cmd += ['-r', topic + ':=' + root + topic]
    status = node.create_publisher(VehicleStatus, root+topics[1], 1)
    velocity = node.create_publisher(Twist, root+topics[0], 1)
    commands, outputs = [], []
    node.create_subscription(VehicleCommand, root+topics[2], commands.append, qos_profile_sensor_data)
    node.create_subscription(TrajectorySetpoint, root+topics[4], outputs.append, qos_profile_sensor_data)
    state = VehicleStatus()
    turn = Twist()
    turn.angular.z = .4

    def run(seconds, motion=turn, feedback=True):
        end = time.monotonic()+seconds
        outputs.clear()
        while time.monotonic() < end:
            if feedback:
                status.publish(state)
            if motion:
                velocity.publish(motion)
            rclpy.spin_once(node, timeout_sec=.04)
        assert outputs and not commands
        return outputs[-1].velocity

    process = subprocess.Popen(cmd, start_new_session=True)
    try:
        assert run(3.)[0] == 0
        state.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        assert run(.5)[0] == 0
        state.arming_state = VehicleStatus.ARMING_STATE_ARMED
        assert run(.5, None)[0] == 0
        pivot = run(.8)
        assert abs(pivot[0]-.15) < .001 and pivot[1] < 0
        assert run(.8, None)[0] == 0
        forward = Twist()
        forward.linear.x = .02
        assert abs(run(.8, forward)[0]-.30) < .001
        assert run(1.9, forward, False)[0] == 0
    finally:
        os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=6)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=.05)
        node.destroy_node()
        rclpy.try_shutdown()
    assert not commands and process.returncode == 0
    print('PASS: no mode/arm commands, status gating, pivot, minimum speed, both watchdogs')


if __name__ == '__main__':
    main()
