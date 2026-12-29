"""Dual mapless Nav2. mission:=true runs the harbor shuttle instead of manual goals."""
from copy import deepcopy
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


BOATS = {'catamaran_750': (0.47, 0.29, '54; 231; 255'),
         'monohull_750': (0.43, 0.17, '255; 169; 75')}
SERVERS = {'controller_server': 'nav2_controller', 'planner_server': 'nav2_planner',
           'bt_navigator': 'nav2_bt_navigator'}


def navigation(boat, radius, half_beam, config, folder, crossing, scale=1.0, waypoints=False, px4_sitl=False):
    params = yaml.safe_load((config/'navigation.yaml').read_text())
    if crossing:
        params['controller_server']['FollowPath'].update(
            desired_linear_vel=0.62, lookahead_dist=0.65,
            regulated_linear_scaling_min_speed=0.32,
            approach_velocity_scaling_dist=0.36, cost_scaling_dist=0.24)
    base = boat + '/base_link'
    cost = params.pop('costmap')
    cost['obstacles']['scan']['topic'] = f'/{boat}/scan'
    if scale > 1:
        params['bt_navigator']['plugin_lib_names'].extend([
            'nav2_recovery_node_bt_node', 'nav2_clear_costmap_service_bt_node'])
        params['controller_server']['failure_tolerance'] = 4.0
        params['controller_server']['progress_checker']['movement_time_allowance'] = 26.0
        cost['inflation'].update(inflation_radius=2.05, cost_scaling_factor=2.8)
        params['controller_server']['FollowPath'].update(
            desired_linear_vel=0.60, lookahead_dist=0.88, approach_velocity_scaling_dist=1.0,
            cost_scaling_dist=0.72, inflation_cost_scaling_factor=2.8,
            rotate_to_heading_angular_vel=0.42, max_angular_accel=0.85)
    if px4_sitl:
        params['controller_server']['FollowPath'].update(
            desired_linear_vel=0.35, approach_velocity_scaling_dist=1.6,
            min_approach_linear_velocity=0.08)
        if boat == 'monohull':
            params['controller_server']['FollowPath'].update(
                desired_linear_vel=0.25, approach_velocity_scaling_dist=2.0)
        params['controller_server']['goal_checker'].update(
            xy_goal_tolerance=0.32, yaw_goal_tolerance=0.45)
    for layer, size in [('global_costmap', 36 if scale > 1 else 20),
                        ('local_costmap', 10 if scale > 1 else 6)]:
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
    tree = ET.parse(config/('port_through.xml' if scale > 1 else 'through.xml'))
    for remove in tree.iter('RemovePassedGoals'):
        remove.set('global_frame', 'odom')
        remove.set('robot_base_frame', base)
    through = folder/(boat + '_through.xml')
    tree.write(through)
    params['bt_navigator'].update(robot_base_frame=base,
                                  default_nav_through_poses_bt_xml=str(through),
                                  default_nav_to_pose_bt_xml=str(config/('port_navigation.xml' if scale > 1 else 'navigation.xml')))
    for name in ('controller_server', 'bt_navigator'):
        params[name]['odom_topic'] = f'/{boat}/odom'
    servers = dict(SERVERS)
    if waypoints:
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
    nodes.append(TimerAction(period=1.0, actions=[manager]) if scale > 1 else manager)
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('usv_sim'))
    tmp = tempfile.TemporaryDirectory(prefix='usv_navigation_')
    folder = Path(tmp.name)
    config = share/'config'
    view = yaml.safe_load((share/'rviz2/sensors.rviz').read_text())
    manager = view['Visualization Manager']
    manager['Views']['Current']['Scale'] = 52

    def start_nav(context):
        crossing = (IfCondition(LaunchConfiguration('mission')).evaluate(context)
                    and LaunchConfiguration('route').perform(context) == 'crossing')
        return [node for boat, (radius, half_beam, _) in BOATS.items()
                for node in navigation(boat, radius, half_beam, config, folder, crossing)]

    for boat, (_, _, color) in BOATS.items():
        manager['Displays'].append({
            'Class': 'rviz_default_plugins/Path', 'Enabled': True,
            'Name': boat.split('_')[0].title() + ' path', 'Color': color,
            'Line Style': 'Billboards', 'Line Width': 0.04,
            'Topic': {'Value': f'/{boat}/plan'}})
    manager['Displays'].append({'Class': 'rviz_default_plugins/MarkerArray',
                                'Name': 'Targets', 'Enabled': True,
                                'Topic': {'Value': '/usv/targets'}})
    rviz = folder/'navigation.rviz'
    rviz.write_text(yaml.safe_dump(view, sort_keys=False))
    return LaunchDescription([
        DeclareLaunchArgument('route', default_value='shuttle',
                              choices=['shuttle', 'west', 'crossing']),
        DeclareLaunchArgument('mission', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda ctx: tmp.cleanup())])),
        GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share/'launch/harbor.launch.py')),
            launch_arguments={'demo': 'false', 'rviz': 'false'}.items())]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(rviz)],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
        TimerAction(period=4.0, actions=[OpaqueFunction(function=start_nav)]),
        Node(package='usv_sim', executable='nav_mission.py',
             parameters=[{'use_sim_time': True, 'route': LaunchConfiguration('route')}],
             condition=IfCondition(LaunchConfiguration('mission')), output='screen')
    ])
