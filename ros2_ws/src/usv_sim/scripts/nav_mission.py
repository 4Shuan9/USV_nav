#!/usr/bin/env python3
"""Send independent NavigateToPose goals, never direct motor or velocity commands."""
import rclpy
from action_msgs.msg import GoalStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class Crossing:
    """Harbor-only traffic advisory. Reserve one outbound and return trip per turn."""
    def __init__(self, node):
        self.ferry = None
        self.turn = 1
        node.create_subscription(Odometry, '/crossing/odom', self.observe, qos_profile_sensor_data)

    def observe(self, msg):
        self.ferry = msg

    def can_depart(self, side, now):
        if self.turn != side or self.ferry is None:
            return False
        stamp = self.ferry.header.stamp
        age = (now.nanoseconds - stamp.nanosec) * 1e-9 - stamp.sec
        # Depart just after the ferry clears this lane, while it is still receding.
        # Bounds are specific to the harbor's 12 s crossing and 1.25 m amplitude.
        y = self.ferry.pose.pose.position.y * side
        vy = self.ferry.twist.twist.linear.y * side
        return 0 <= age < 0.25 and -0.56 <= y <= -0.37 and vy < -0.4


class Shuttle:
    def __init__(self, node, boat, side, color, route, crossing):
        self.node, self.boat, self.side = node, boat, side
        self.client = ActionClient(node, NavigateToPose, f'/{boat}/navigate_to_pose')
        self.state = node.create_client(GetState, f'/{boat}/bt_navigator/get_state')
        self.crossing = crossing
        self.leg = 0
        # (x, unsigned lateral offset, face east on arrival)
        self.goals = {
            'shuttle': [(1.35, 0.57, True), (-0.95, 0.70, False)],
            'west': [(-2.65, 1.58, False), (0.0, 0.55, True)],
            'crossing': [(1.58, 0.47, True), (3.65, 0.07, False),
                         (1.61, 0.47, True)]
        }[route]
        self.ready_at = 0
        self.marker = Marker()
        self.marker.header.frame_id = 'odom'
        self.marker.ns = boat
        self.marker.type = Marker.CYLINDER
        self.marker.scale.x = self.marker.scale.y = 0.30
        self.marker.scale.z = 0.04
        self.marker.color.r, self.marker.color.g, self.marker.color.b = color
        self.marker.color.a = 0.8
        self.marker.action = Marker.DELETE

    def tick(self):
        now = self.node.get_clock().now()
        if self.ready_at is None or now.nanoseconds < self.ready_at or not self.client.server_is_ready():
            return
        if self.crossing and self.leg and not self.crossing.can_depart(self.side, now):
            return
        if self.state.service_is_ready():
            self.ready_at = None
            self.state.call_async(GetState.Request()).add_done_callback(self.send_when_active)

    def send_when_active(self, future):
        now = self.node.get_clock().now()
        if (future.result().current_state.id != State.PRIMARY_STATE_ACTIVE or
                (self.crossing and self.leg and not self.crossing.can_depart(self.side, now))):
            self.ready_at = now.nanoseconds + 500_000_000
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'odom'
        goal.pose.header.stamp = now.to_msg()
        pose = goal.pose.pose
        x, y, face_east = self.goals[self.leg]
        pose.position.x = x
        pose.position.y = self.side * y
        pose.orientation.w = float(face_east)
        pose.orientation.z = float(not face_east)
        self.marker.pose = pose
        self.marker.action = Marker.ADD
        self.node.get_logger().info(f'{self.boat} goal {pose.position.x}, {pose.position.y}')
        self.client.send_goal_async(goal).add_done_callback(self.accepted)

    def accepted(self, future):
        handle = future.result()
        if handle.accepted:
            handle.get_result_async().add_done_callback(self.finished)
        else:
            self.ready_at = self.node.get_clock().now().nanoseconds + 2_000_000_000
            self.node.get_logger().warn(f'{self.boat} rejected, waiting for Nav2 activation')

    def finished(self, future):
        status = future.result().status
        self.marker.action = Marker.DELETE
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.node.get_logger().error(f'{self.boat} mission stopped, status={status}')
            return
        self.node.get_logger().info(f'{self.boat} arrived')
        self.leg += 1
        if self.leg == len(self.goals):
            if self.crossing:
                self.crossing.turn = -self.side
                self.leg = 1
            else:
                self.leg = 0
        if self.crossing:
            self.node.get_logger().info(f'{self.boat} waiting for a clear crossing')
        self.ready_at = self.node.get_clock().now().nanoseconds + 2_000_000_000


def main():
    rclpy.init()
    node = Node('harbor_mission')
    route = node.declare_parameter('route', 'shuttle').value
    crossing = Crossing(node) if route == 'crossing' else None
    boats = [Shuttle(node, 'catamaran_750', 1, (0.21, 0.91, 1.0), route, crossing),
             Shuttle(node, 'monohull_750', -1, (1.0, 0.66, 0.29), route, crossing)]
    targets = node.create_publisher(MarkerArray, '/usv/targets', 1)

    def update():
        for boat in boats:
            boat.tick()
        targets.publish(MarkerArray(markers=[boat.marker for boat in boats]))

    node.create_timer(0.10, update)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
