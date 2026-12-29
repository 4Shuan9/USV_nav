#!/usr/bin/env python3
"""Launch one isolated harbor, follow the G7 route and cancel an active return."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import tempfile
import time

ROUTE = [(1.8, 0., 0.), (3.3, 0., 0.), (5.2, .45, .25)]


def exercise(args, proc):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data as qos
    from nav2_msgs.action import FollowWaypoints, NavigateThroughPoses
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import LaserScan
    from px4_msgs.msg import EstimatorStatusFlags, VehicleStatus
    from gz.transport13 import Node
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.odometry_with_covariance_pb2 import OdometryWithCovariance
    from nav2_msgs.srv import ManageLifecycleNodes

    rclpy.init()
    node = rclpy.create_node('test_port_acceptance')
    prefix = '/' + args.boat
    action = NavigateThroughPoses if args.through else FollowWaypoints
    client = ActionClient(node, action, prefix+('/navigate_through_poses' if args.through else '/follow_waypoints'))
    gz = Node()
    last, motors = {}, {}
    leaked = []
    if args.mode != 'rf2o':
        if not gz.subscribe(OdometryWithCovariance, '/model/'+args.boat+'/odometry_with_covariance',
                            lambda _: leaked.append(True) if not leaked else None):
            raise RuntimeError('Cannot monitor PX4 simulator vision input')
    if args.mode == 'indoor':
        node.create_subscription(Odometry, prefix+'/odom_rf2o', lambda msg:
                                 last.update(rf=(time.monotonic(), msg)), qos)

    def listen(key):
        def receive(msg):
            last[key] = (time.monotonic(), msg)
        return receive

    def thrust(key):
        def receive(msg):
            motors[key] = (time.monotonic(), msg.data)
        return receive

    for key in ('odom', 'odom_ground_truth'):
        node.create_subscription(Odometry, prefix+'/'+key, listen(key), qos)
    node.create_subscription(LaserScan, prefix+'/scan', listen('scan'), qos)
    if args.mode != 'rf2o':
        node.create_subscription(EstimatorStatusFlags, '/port_sitl/fmu/out/estimator_status_flags',
                                 listen('flags'), qos)
        node.create_subscription(VehicleStatus, '/port_sitl/fmu/out/vehicle_status_v1',
                                 listen('status'), qos)
    for suffix in ('', '_drive'):
        for side in ('port', 'stbd'):
            topic = '/model/'+args.boat+suffix+'/joint/motor_'+side+'_joint/cmd_thrust'
            gz.subscribe(Double, topic, thrust(side+suffix))

    def wait(predicate, timeout, reason):
        deadline = time.monotonic()+timeout
        while not predicate():
            if proc.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError(reason + ' topics=' + str(list(last)))
            rclpy.spin_once(node, timeout_sec=.05)

    def fresh(key):
        return key in last and time.monotonic()-last[key][0] < 2

    def localization():
        if not all(fresh(key) for key in ('scan','odom','odom_ground_truth')):
            return False
        if args.mode == 'rf2o':
            return True
        if not fresh('flags') or not fresh('status'):
            return False
        flags, status = last['flags'][1], last['status'][1]
        armed = (status.arming_state == VehicleStatus.ARMING_STATE_ARMED
                 and status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)
        if args.mode == 'indoor':
            return (fresh("rf") and armed and flags.cs_ev_pos and flags.cs_ev_vel and flags.cs_mag
                    and not flags.cs_gnss_pos and not flags.cs_gnss_vel)
        return armed and flags.cs_gnss_pos and flags.cs_gnss_vel and not flags.cs_ev_pos and not flags.cs_ev_vel

    def get(future, timeout=8):
        wait(future.done, timeout, 'Nav2 action timeout')
        return future.result()

    def send(route):
        goal = action.Goal()
        for x, y, yaw in route:
            pose = PoseStamped()
            pose.header.frame_id = 'odom'
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.w = math.cos(yaw/2)
            pose.pose.orientation.z = math.sin(yaw/2)
            goal.poses.append(pose)
        handle = get(client.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('Goal rejected')
        return handle

    def stable_stop(label):
        start = time.monotonic()
        origin = xy('odom_ground_truth')
        since = None
        peak = 0.

        def held():
            nonlocal since, peak
            now = time.monotonic()
            samples = list(motors.values())
            if len(samples) != 4 or not all(t >= start and now-t < .25 and abs(f) < .1
                                            for t, f in samples):
                since, peak = None, 0.
                return False
            since = since or now
            peak = max(peak, max(abs(f) for _, f in samples))
            return now-since >= 1.0

        wait(held, 8, 'Unstable stop at '+label)
        if not fresh('odom_ground_truth') or last['odom_ground_truth'][0] < since:
            raise RuntimeError('Missing coast measurement')
        report[label] = dict(held_s=1.0, peak_N=round(peak, 5),
                             displacement_m=round(math.dist(origin, xy('odom_ground_truth')), 4))

    def xy(key):
        p = last[key][1].pose.pose.position
        return [round(p.x, 4), round(p.y, 4)]

    try:
        wait(lambda: client.server_is_ready() and localization()
             and 'Managed nodes are active' in args.log.read_text(errors='ignore'),
             65, 'Navigation or requested positioning source unavailable')
        report = dict(boat=args.boat, mode=args.mode, guard=not args.no_guard,
                      lidar_noise=args.noise, rear_blind_deg=args.blind,
                      scan_samples=len(last['scan'][1].ranges))
        report['range_m'] = last['scan'][1].range_max
        if args.mode != 'rf2o':
            report['ekf'] = {k: getattr(last['flags'][1], 'cs_'+k)
                             for k in ('ev_pos','ev_vel','gnss_pos','gnss_vel','mag')}
        if args.through:
            report['action'] = 'navigate_through_poses'
        if report['scan_samples'] != round(720-2*args.blind):
            raise RuntimeError('Unexpected lidar aperture')
        print('ready', report, flush=True)
        start = time.monotonic()
        result = get(send(ROUTE).get_result_async(), 120)
        if result.status != 4 or getattr(result.result, "missed_waypoints", []) or not localization():
            raise RuntimeError(f'Route failed: {result}, odom={xy("odom")}')
        report.update(waypoints=len(ROUTE), seconds=round(time.monotonic()-start, 2),
                      odom=xy('odom'), truth=xy('odom_ground_truth'))
        if args.mode == 'indoor':
            report['rf2o'] = xy('rf')
        stable_stop('arrival')
        handle = send(ROUTE[:1])
        wait(lambda: all(abs(motors[k][1]) > 1 for k in ('port','stbd')), 12, 'Return inactive')
        paused = None
        try:
            if args.drop_rf2o:
                # Fault injection is restricted to this test's own launch session.
                match = re.search(r'\[rf2o_laser_odometry_node-\d+\]: process started with pid \[(\d+)\]',
                                  args.log.read_text(errors='ignore'))
                pid = int(match.group(1)) if match else 0
                if (not pid or os.getsid(pid) != proc.pid or
                        Path(f'/proc/{pid}/exe').resolve().name != 'rf2o_laser_odometry_node'):
                    raise RuntimeError('Cannot verify private rf2o process')
                os.kill(pid, signal.SIGSTOP)
                paused = pid
                stable_stop('rf2o_loss')
                wait(lambda: fresh('flags') and not fresh('rf') and
                     not last['flags'][1].cs_ev_pos and not last['flags'][1].cs_ev_vel,
                     18, 'PX4 continued external fusion after rf2o loss')
                report['ev_stopped'] = True
            if not get(handle.cancel_goal_async()).goals_canceling or get(handle.get_result_async()).status != 5:
                raise RuntimeError('Return did not cancel')
        finally:
            if paused:
                os.kill(paused, signal.SIGCONT)
        stable_stop('cancel')
        if leaked:
            raise RuntimeError('Ground truth on PX4 external vision input')
        if args.mode != 'rf2o':
            report['sim_vision_leak'] = False
        report.update(cancelled=True, max_residual_N=round(max(abs(f) for _, f in motors.values()), 4))
        # Deactivate controllers before SIGINT can race the costmap update threads.
        manager = node.create_client(ManageLifecycleNodes, prefix+'/lifecycle_manager_navigation/manage_nodes')
        if not manager.wait_for_service(timeout_sec=3) or not get(manager.call_async(
                ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)), 15).success:
            raise RuntimeError('Nav2 lifecycle shutdown failed')
        return report
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--boat', choices=['monohull','catamaran'], required=True)
    parser.add_argument('--mode', choices=['rf2o','indoor','sitl'], required=True)
    parser.add_argument('--px4-dir', default=str(Path.home()/'PX4-Autopilot'))
    parser.add_argument('--drop-rf2o', action='store_true', help='Pause private rf2o during indoor return')
    parser.add_argument('--through', action='store_true')
    parser.add_argument('--no-guard', action='store_true')
    parser.add_argument('--lidar-range', type=float, default=16.)
    parser.add_argument('--noise', type=float, default=0.)
    parser.add_argument('--blind', type=float, default=0.)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    if args.drop_rf2o and args.mode != 'indoor':
        parser.error('--drop-rf2o requires --mode indoor')
    if args.out and args.out.suffix != '.json':
        parser.error('--out must use the .json suffix')
    if args.mode != 'rf2o' and subprocess.run(['pgrep','-x','px4'], stdout=subprocess.DEVNULL).returncode == 0:
        raise SystemExit('A PX4 process is already running. Use one instance at a time.')
    with tempfile.TemporaryDirectory(prefix='test_usv_port_') as folder:
        os.environ.update(GZ_PARTITION=f'test_port_{os.getpid()}', GZ_IP='127.0.0.1',
                          ROS_DOMAIN_ID=str(40+os.getpid()%50), ROS_LOG_DIR=folder)
        args.log = Path(folder)/'test_launch.log' if not args.out else args.out.with_suffix('.log')
        cmd = ['ros2','launch','usv_sim','port.launch.py','boat:='+args.boat,'rviz:=false',
               'headless:=true','indoor_mode:='+str(args.mode!='sitl').lower(),
               'px4_sitl:='+str(args.mode!='rf2o').lower(), 'px4_dir:='+args.px4_dir,
               'traffic_guard:='+str(not args.no_guard).lower(), 'lidar_noise:='+str(args.noise),
               'lidar_range:='+str(args.lidar_range), 'rear_blind_deg:='+str(args.blind)]
        with args.log.open('w') as out:
            proc = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                result = exercise(args, proc)
            except Exception:
                print(args.log.read_text(errors='ignore')[-1600:])
                raise
            finally:
                # Ask the isolated headless server to exit between physics steps.
                if proc.poll() is None:
                    try:
                        subprocess.run(['gz', 'service', '-s', '/server_control',
                                        '--reqtype', 'gz.msgs.ServerControl',
                                        '--reptype', 'gz.msgs.Boolean', '--timeout', '1500',
                                        '--req', 'stop: true'], timeout=4, stdout=out, stderr=out)
                        proc.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        pass
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=25)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGTERM)
                        proc.wait(timeout=8)
        log = args.log.read_text(errors='ignore')
        if any(
                'rf2o_laser_odometry' in line and 'passed to lookupTransform' in line
                for line in log.splitlines()):
            raise RuntimeError('rf2o missed laser extrinsics on its first scan')
        if proc.returncode or 'Traceback (most recent call last)' in log or any(
                'process has died' in line and not ('MicroXRCEAgent' in line and 'exit code -2,' in line)
                for line in log.splitlines()):
            raise RuntimeError('Abnormal shutdown, inspect launch output')
        encoded = json.dumps(result, ensure_ascii=False)
        if args.out:
            args.out.write_text(encoded+'\n')
        print(encoded)


if __name__ == '__main__':
    main()
