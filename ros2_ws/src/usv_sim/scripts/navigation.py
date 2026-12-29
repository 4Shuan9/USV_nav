"""Configure Nav2 and active-session helpers for the harbor simulation."""
from copy import deepcopy
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

from launch.actions import TimerAction
from launch_ros.actions import Node


SCALE = 1.80 / .75
BOATS = {'catamaran_750': (0.29, '54; 231; 255'),
         'monohull_750': (0.17, '255; 169; 75')}
SERVERS = {'controller_server': 'nav2_controller', 'planner_server': 'nav2_planner',
           'bt_navigator': 'nav2_bt_navigator'}


def vessel_radius(beam, scale=SCALE):
    return round(scale*(.38**2+beam**2)**.5+.03, 3)


def active_state_path():
    return Path(f"/tmp/usv_sim_active_{os.environ.get('ROS_DOMAIN_ID', '0')}.json")


def write_active_boat(boat):
    active_state_path().write_text(json.dumps({'boat': boat, 'pid': os.getpid()}))


def clear_active_boat():
    path = active_state_path()
    try:
        data = json.loads(path.read_text())
    except (OSError, json.JSONDecodeError):
        return
    if data.get('pid') == os.getpid():
        path.unlink(missing_ok=True)


def resolve_boat(arg):
    if arg != 'auto':
        return arg
    path = active_state_path()
    try:
        data = json.loads(path.read_text())
        pid = int(data['pid'])
        boat = data['boat']
        os.kill(pid, 0)
        if boat in ('catamaran', 'monohull'):
            return boat
    except (OSError, ValueError, KeyError, json.JSONDecodeError):
        pass
    return 'catamaran'


def navigation(boat, radius, half_beam, config, folder, scale=SCALE):
    params = yaml.safe_load((config/'navigation.yaml').read_text())
    base = boat + '/base_link'
    cost = params.pop('costmap')
    cost['obstacles']['scan']['topic'] = f'/{boat}/scan'
    params['bt_navigator']['plugin_lib_names'].extend([
        'nav2_recovery_node_bt_node', 'nav2_clear_costmap_service_bt_node'])
    params['controller_server']['failure_tolerance'] = 4.0
    params['controller_server']['progress_checker']['movement_time_allowance'] = 26.0
    cost['inflation'].update(inflation_radius=2.05, cost_scaling_factor=2.8)
    params['controller_server']['FollowPath'].update(
        desired_linear_vel=0.35, lookahead_dist=0.88, approach_velocity_scaling_dist=1.6,
        min_approach_linear_velocity=0.08, cost_scaling_dist=0.72,
        inflation_cost_scaling_factor=2.8, rotate_to_heading_angular_vel=0.42,
        max_angular_accel=0.85)
    if boat == 'monohull':
        params['controller_server']['FollowPath'].update(
            desired_linear_vel=0.25, approach_velocity_scaling_dist=2.0)
    params['controller_server']['goal_checker'].update(
        xy_goal_tolerance=0.32, yaw_goal_tolerance=0.45)
    for layer, size in [('global_costmap', 36),
                        ('local_costmap', 10)]:
        params[layer] = {layer: {'ros__parameters': dict(
            deepcopy(cost), robot_base_frame=base, robot_radius=radius, width=size, height=size,
            use_sim_time=True)}}
    # Plan conservatively, but check turns with the oriented hull at local resolution.
    local = params['local_costmap']['local_costmap']['ros__parameters']
    local.pop('robot_radius')
    local.update(resolution=0.025, footprint_padding=0.025,
                 footprint=str([[round(x*scale, 4), round(y*scale, 4)] for x, y in (
                     (0.38, half_beam), (-0.38, half_beam),
                     (-0.38, -half_beam), (0.38, -half_beam))]))
    # RemovePassedGoals has its own map/base_link defaults, independent of Nav2.
    tree = ET.parse(config/'port_through.xml')
    for remove in tree.iter('RemovePassedGoals'):
        remove.set('global_frame', 'odom')
        remove.set('robot_base_frame', base)
    through = folder/(boat + '_through.xml')
    tree.write(through)
    params['bt_navigator'].update(robot_base_frame=base,
                                  default_nav_through_poses_bt_xml=str(through),
                                  default_nav_to_pose_bt_xml=str(config/'port_navigation.xml'))
    for name in ('controller_server', 'bt_navigator'):
        params[name]['odom_topic'] = f'/{boat}/odom'
    servers = dict(SERVERS)
    servers['waypoint_follower'] = 'nav2_waypoint_follower'
    params['waypoint_follower'] = {
        'stop_on_failure': True,
        'waypoint_task_executor_plugin': 'wait_at_waypoint',
        'wait_at_waypoint': {
            'plugin': 'nav2_waypoint_follower::WaitAtWaypoint',
            'enabled': False,
        },
    }
    for name in servers:
        params[name] = {'ros__parameters': dict(params[name], use_sim_time=True)}
    path = folder/(boat + '.yaml')
    path.write_text(yaml.safe_dump({boat: params}, sort_keys=False))
    # Both vessels use the same world odom and global /tf tree.
    nodes = [Node(package=pkg, executable=name, name=name, namespace=boat,
                  parameters=[str(path)], output='screen') for name, pkg in servers.items()]
    manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_navigation', namespace=boat,
                      parameters=[dict(use_sim_time=True, autostart=True,
                                       node_names=list(servers), bond_timeout=10.0)])
    nodes.append(TimerAction(period=1.0, actions=[manager]))
    return nodes
