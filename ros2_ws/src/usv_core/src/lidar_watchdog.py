#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import subprocess
import time


class LidarWatchdog(Node):
    def __init__(self):
        super().__init__('lidar_watchdog')
        self.subscription = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.last_msg_time = self.get_clock().now()

        self.timer = self.create_timer(1.0, self.check_timeout)
        self.timeout_sec = 3.0
        self.restart_cooldown_sec = 5.0
        self.last_restart_time = None
        self.lidar_proc = None

        self.get_logger().info("[INIT] Lidar Watchdog started. Monitoring /scan...")

    def scan_callback(self, msg):
        self.last_msg_time = self.get_clock().now()

    def check_timeout(self):
        if self.lidar_proc is not None and self.lidar_proc.poll() is not None:
            self.lidar_proc = None

        now = self.get_clock().now()
        elapsed = (now - self.last_msg_time).nanoseconds / 1e9
        if elapsed <= self.timeout_sec:
            return

        if self.last_restart_time is not None:
            since_restart = (now - self.last_restart_time).nanoseconds / 1e9
            if since_restart < self.restart_cooldown_sec:
                return

        self.get_logger().error(f"Lidar data timeout ({elapsed:.1f}s)! Restarting lidar node...")
        self.restart_lidar(now)

    def restart_lidar(self, now):
        if self.lidar_proc is not None and self.lidar_proc.poll() is None:
            self.lidar_proc.terminate()
            try:
                self.lidar_proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self.lidar_proc.kill()
                self.lidar_proc.wait(timeout=1.0)
            self.lidar_proc = None
        else:
            subprocess.run(['pkill', '-f', 'm1ct_d2'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

        time.sleep(1.0)

        self.lidar_proc = subprocess.Popen(['ros2', 'run', 'm1ct_d2', 'm1ct_d2'])
        self.last_restart_time = now
        self.last_msg_time = now
        self.get_logger().info("Lidar restart command issued.")


def main(args=None):
    rclpy.init(args=args)
    node = LidarWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.lidar_proc is not None and node.lidar_proc.poll() is None:
            node.lidar_proc.terminate()
            try:
                node.lidar_proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                node.lidar_proc.kill()
                node.lidar_proc.wait(timeout=1.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()