"""Launch harbor perception: standard GNSS odom + LiDAR bridge, or backup LiDAR odom."""
from pathlib import Path
from runpy import run_path
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart, OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def build_rviz_config(share, folder, boat, original, color):
    view = yaml.safe_load((share/'rviz2/sensors.rviz').read_text())
    manager = view['Visualization Manager']
    manager['Views']['Current'].update(Scale=19, X=0)
    displays = manager['Displays']
    for display in displays[:]:
        if display['Class'].endswith('/LaserScan'):
            if original not in display['Topic']['Value']:
                displays.remove(display)
            else:
                display['Topic']['Value'] = f'/{boat}/scan'
                display['Size (m)'] = .09
        elif display['Class'].endswith('/Grid'):
            display.update({'Plane Cell Count': 70})
    displays.append({'Class': 'rviz_default_plugins/Path', 'Enabled': True,
                     'Name': 'Plan', 'Color': color, 'Line Style': 'Billboards',
                     'Line Width': .08, 'Topic': {'Value': f'/{boat}/plan'}})
    displays.append({'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True,
                     'Name': 'Port traffic', 'Topic': {'Value': f'/{boat}/traffic'}})
    view['Panels'].append({'Class': 'nav2_rviz_plugins/Navigation 2',
                           'Name': 'Navigation 2'})
    manager['Tools'].append({'Class': 'nav2_rviz_plugins/GoalTool'})
    rviz_path = folder/'port.rviz'
    rviz_path.write_text(yaml.safe_dump(view, sort_keys=False))
    return rviz_path


def start(context):
    mode = LaunchConfiguration('mode').perform(context)
    gyro_aid = LaunchConfiguration('gyro_aid').perform(context) == 'true'
    share = Path(get_package_share_directory('usv_sim'))
    nav = run_path(str(share/'scripts/navigation.py'))
    boat = nav['resolve_boat'](LaunchConfiguration('boat').perform(context))
    original = boat+'_750'
    _, color = nav['BOATS'][original]

    tmp = tempfile.TemporaryDirectory(prefix='usv_perception_')
    folder = Path(tmp.name)
    rviz_file = build_rviz_config(share, folder, boat, original, color)

    scan_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                       name='usv_scan_bridge', output='screen',
                       arguments=[f'/{boat}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'])

    actions = [
        LogInfo(msg=f'[usv_perception] boat={boat} mode={mode}' +
                (f' gyro_aid={gyro_aid}' if mode == 'lidar' else '')),
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda ctx: tmp.cleanup())])),
    ]

    if mode == 'lidar':
        # Indoor/GNSS-denied backup: rf2o reads laser extrinsics only on its first scan.
        # Delay scan bridging briefly so DDS delivers latched static TF first.
        rf2o = Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
                    name='rf2o_laser_odometry', namespace=boat, output='screen',
                    parameters=[{
                        'use_sim_time': True, 'laser_scan_topic': f'/{boat}/scan',
                        'odom_topic': f'/{boat}/odom_rf2o' if gyro_aid else f'/{boat}/odom',
                        'publish_tf': False, 'base_frame_id': f'{boat}/base_link',
                        'odom_frame_id': 'odom', 'init_pose_from_topic': '', 'freq': 20.0,
                    }])
        actions.append(RegisterEventHandler(OnProcessStart(
            target_action=rf2o, on_start=[TimerAction(period=1., actions=[scan_bridge])])))
        actions.append(rf2o)
        if gyro_aid:
            actions.append(Node(package='usv_sim', executable='port_rf2o.py', namespace=boat,
                                parameters=[{'use_sim_time': True, 'output_topic': 'odom'}],
                                output='screen'))
    else:
        actions.append(scan_bridge)
        actions.append(Node(package='usv_sim', executable='port_odom.py', namespace=boat,
                            parameters=[{'use_sim_time': True}], output='screen'))

    actions.append(Node(package='rviz2', executable='rviz2', namespace=boat,
                        arguments=['-d', str(rviz_file)],
                        parameters=[{'use_sim_time': True}],
                        condition=IfCondition(LaunchConfiguration('rviz'))))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='gnss', choices=['gnss', 'lidar'],
                              description='Localization mode: gnss (standard) or lidar (indoor backup)'),
        DeclareLaunchArgument('gyro_aid', default_value='true', choices=['true', 'false'],
                              description='Align rf2o increments with gyro yaw in lidar mode'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('boat', default_value='auto', choices=['auto', 'catamaran', 'monohull']),
        OpaqueFunction(function=start)])
