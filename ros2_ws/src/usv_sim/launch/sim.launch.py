"""Launch one 1.8 m survey vessel in the shared harbor."""
from pathlib import Path
from runpy import run_path
import tempfile
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessStart, OnShutdown, OnProcessExit
from launch.actions import Shutdown
from launch.substitutions import LaunchConfiguration

SCALE = 1.80 / .75


def enlarge(model, boat):
    """Froude similarity at constant density. Coefficients are simulation estimates."""
    model.set('name', boat)
    for mesh in model.findall('.//geometry/mesh'):
        if mesh.find('scale') is None:
            ET.SubElement(mesh, 'scale').text = '1 1 1'
    for pose in model.iter('pose'):
        values = pose.text.split()
        values[:3] = [str(float(v)*SCALE) for v in values[:3]]
        pose.text = ' '.join(values)
    powers = {
        1: ['.//geometry/mesh/scale', './/geometry/box/size', './/geometry/cylinder/length',
            './/geometry/cylinder/radius', 'plugin/propeller_diameter'],
        3: ['.//mass', 'plugin/limit', 'plugin/deadband', 'plugin/min_thrust_cmd',
            'plugin/max_thrust_cmd', *['.//fluid_added_mass/'+k for k in ('xx','yy','zz')]],
        .5: ['plugin/tau'],
        2: ['plugin/xUabsU', 'plugin/yVabsV'],
        2.5: ['plugin/xU', 'plugin/yV', 'plugin/zW'],
        4.5: ['plugin/kP', 'plugin/mQ', 'plugin/nR'],
        5: ['.//inertia/*', *['.//fluid_added_mass/'+k for k in ('pp','qq','rr')], 'plugin/nRabsR'],
    }
    for exponent, paths in powers.items():
        for path in paths:
            for tag in model.findall(path):
                tag.text = ' '.join(str(float(v)*SCALE**exponent) for v in tag.text.split())
    for ns in model.findall('plugin/namespace'):
        ns.text = boat+'_drive'
    for sensor in model.findall('link/sensor'):
        sensor.find('topic').text = '/' + boat + '/' + sensor.findtext('topic').split('/',2)[2]
        sensor.find('gz_frame_id').text = boat+'/'+sensor.get('name')
    for key in ['robot_base_frame', 'odom_topic', 'tf_topic']:
        tag = model.find('plugin/'+key)
        tag.text = tag.text.replace(boat+'_750', boat)
    # PX4 GZBridge treats the default covariance topic as external vision.
    # Keep simulator truth off the EKF input even when rf2o is disconnected.
    publisher = model.find("plugin[odom_topic]")
    ET.SubElement(publisher, 'odom_covariance_topic').text = f'/{boat}/truth_covariance'
    model.find('pose').text = '0 0 0 0 0 0'
    # Low, virtual horizontal scan plane to detect floating objects below the roof.
    laser = model.find("link/sensor[@type='gpu_lidar']")
    laser.find('pose').text = '0 0 0.28 0 0 0'
    ET.SubElement(laser.find('lidar'), 'visibility_mask').text = '1'
    for visual in model.findall('link/visual'):
        ET.SubElement(visual, 'visibility_flags').text = '2'


def start(context):
    boat = LaunchConfiguration('boat').perform(context)
    mode = LaunchConfiguration('indoor_mode').perform(context)
    sitl = LaunchConfiguration('px4_sitl').perform(context) == 'true'
    indoor = not sitl if mode == 'auto' else mode == 'true'
    aided = indoor and sitl and LaunchConfiguration('gyro_aid').perform(context) == 'true'
    ev_topic = 'odom_aided' if aided else 'odom_rf2o'
    guard_on = LaunchConfiguration('traffic_guard').perform(context) == 'true'
    lidar_range = float(LaunchConfiguration('lidar_range').perform(context))
    if not 1 <= lidar_range <= 100:
        raise ValueError('lidar_range must be between 1 and 100 m')
    noise = float(LaunchConfiguration('lidar_noise').perform(context))
    blind = float(LaunchConfiguration('rear_blind_deg').perform(context))
    if not (0 <= noise <= 1 and 0 <= blind <= 180):
        raise ValueError('Invalid lidar_noise (0..1 m) or rear_blind_deg (0..180)')
    delays = [float(LaunchConfiguration(k+'_delay').perform(context))
              for k in ('rf2o', 'nav2', 'offboard')]
    if not all(0 <= d <= 120 for d in delays):
        raise ValueError('Startup delays must be between 0 and 120 seconds')
    original = boat+'_750'
    share = Path(get_package_share_directory('usv_sim'))
    here = share/'launch'
    tmp = tempfile.TemporaryDirectory(prefix='usv_port_')
    folder = Path(tmp.name)
    model_file = folder/'active.sdf'
    populate = run_path(str(here/'basin.py'))['populate']
    sensors = run_path(str(here/'sensors.launch.py'))['sensor_launch']
    controls = run_path(str(here/'control.launch.py'))['controller_actions']
    nav = run_path(str(here/'navigation.launch.py'))

    px4 = run_path(str(here/'port_sitl.py')) if sitl else None
    traffic = ('patrol_speedboat', 'shuttle_cabin')
    routes = {}

    def environment(world, assets):
        world.set('name', 'basin')
        buoyancy = world.find('plugin[graded_buoyancy]')
        for enabled in buoyancy.findall('enable'):
            buoyancy.remove(enabled)
        ET.SubElement(buoyancy, 'enable').text = boat+'::base_link'
        model = world.find(f"model[@name='{original}']")
        enlarge(model, boat)
        sensor = model.find("link/sensor[@type='gpu_lidar']")
        if sitl and indoor:
            sensor.find('update_rate').text = '20'
        sensor.find('lidar/range/max').text = str(lidar_range)
        if noise:
            sensor.find('lidar').append(ET.fromstring(
                f'<noise><type>gaussian</type><mean>0</mean><stddev>{noise}</stddev></noise>'))
        if blind:
            scan = sensor.find('lidar/scan/horizontal')
            scan.find('min_angle').text = str(-3.14159265359 + blind*0.00872664626)
            scan.find('max_angle').text = str(3.13286600733 - blind*0.00872664626)
            scan.find('samples').text = str(round(720 - 2*blind))
        if sitl:
            px4['add_px4_sensors'](world, model, boat)
        root = ET.Element("sdf", version="1.10")
        root.append(model)
        ET.ElementTree(root).write(model_file)
        populate(world, assets, folder)
        for name in traffic:
            target = world.find(f"model[@name='{name}']")
            patrol = target.find("plugin[@name='usv::Patrol']")
            x, y, _, _, _, yaw = map(float, patrol.findtext('center').split())
            size = target.findtext('link/collision/geometry/box/size')
            length, width, _ = map(float, size.split())
            routes[name] = [length, width, x, y, yaw,
                            float(patrol.findtext('a')), float(patrol.findtext('b'))]
            target.append(ET.fromstring(f"""<plugin filename="gz-sim-odometry-publisher-system"
                name="gz::sim::systems::OdometryPublisher">
                <dimensions>3</dimensions><odom_publish_frequency>20</odom_publish_frequency>
                <odom_frame>odom</odom_frame><robot_base_frame>{name}/hull</robot_base_frame>
                <odom_topic>/{name}/odom</odom_topic></plugin>"""))

    _, beam, color = nav['BOATS'][original]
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
    rviz = folder/'port.rviz'
    rviz.write_text(yaml.safe_dump(view, sort_keys=False))
    odom_remaps = [(f'/{boat}/odom', f'/{boat}/odom_ground_truth')] if indoor or sitl else []
    launch = sensors(environment=environment, selected=original, channels_for=(boat,),
                     extra_channels=[f'/{n}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' for n in traffic],
                     bridge_remappings=odom_remaps, separate_scan=indoor, headless=LaunchConfiguration('headless').perform(context) == 'true',
                     camera='5 -19 26 0 0.923 1.828', view_file=rviz, rviz_namespace=boat)
    radius = round(SCALE*(.38**2+beam**2)**.5+.03, 3)
    guard = Node(package='usv_sim', executable='port_traffic.py', namespace=boat,
                 parameters=[{'use_sim_time': True, 'radius': radius, 'enabled': guard_on,
                              'own_topic': 'odom_ground_truth' if indoor or sitl else 'odom', **routes}], output='screen')
    nodes = nav['navigation'](boat, radius,
                              beam, share/'config', folder, False, scale=SCALE, waypoints=True, px4_sitl=sitl)
    localization = []
    if indoor:
        # sensor_frames broadcasts odom -> base_link from the active odometry topic.
        rf2o = Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
                    name='rf2o_laser_odometry', namespace=boat, output='screen',
                    parameters=[{
                        'use_sim_time': True, 'laser_scan_topic': f'/{boat}/scan',
                        'odom_topic': f'/{boat}/odom_rf2o' if sitl else f'/{boat}/odom', 'publish_tf': False,
                        'base_frame_id': f'{boat}/base_link', 'odom_frame_id': 'odom',
                        'init_pose_from_topic': '', 'freq': 20.0 if sitl else 10.0,
                    }])
        # rf2o reads the laser extrinsics only on its first scan. Allow DDS to
        # deliver the latched static transforms before connecting the scan.
        scan_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                           name='usv_scan_bridge', output='screen',
                           arguments=[f'/{boat}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'])
        localization.append(RegisterEventHandler(OnProcessStart(
            target_action=rf2o, on_start=[TimerAction(period=1., actions=[scan_bridge])])))
        localization.append(TimerAction(period=delays[0], actions=[rf2o]))
        if aided:
            localization.append(Node(package='usv_sim', executable='port_rf2o.py', namespace=boat,
                                     parameters=[{'use_sim_time': True}], output='screen'))
        if sitl:
            localization.append(Node(package='usv_core', executable='rf2o_to_px4', namespace=boat,
                parameters=[{'use_sim_time': True, 'use_sample_stamp': True}],
                remappings=[('/odom_rf2o', f'/{boat}/{ev_topic}'),
                            ('/fmu/in/vehicle_visual_odometry', '/port_sitl/fmu/in/vehicle_visual_odometry')]))
    if sitl:
        propulsion = px4['sitl_actions'](
            folder, boat, model_file, LaunchConfiguration('px4_dir').perform(context),
            int(LaunchConfiguration('xrce_port').perform(context)), indoor, delays[2], ev_topic)
    else:
        propulsion = controls((boat,), model_file, [('cmd_vel', 'guarded_cmd_vel')])
    ready = Node(package='usv_sim', executable='port_ready.py', namespace=boat,
                 parameters=[{'use_sim_time': True}], output='screen')

    def start_navigation(event, context):
        if context.is_shutdown:
            return []
        return nodes if event.returncode == 0 else [Shutdown(reason='Harbor readiness failed')]

    return [RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=start_navigation)),
            RegisterEventHandler(OnShutdown(on_shutdown=[
                OpaqueFunction(function=lambda ctx: tmp.cleanup())])),
            *launch.entities, *localization, guard,
            *propulsion,
            TimerAction(period=delays[1], actions=[ready])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('boat', default_value='catamaran', choices=['catamaran', 'monohull']),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('traffic_guard', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rf2o_delay', default_value='2.0'),
        DeclareLaunchArgument('nav2_delay', default_value='4.0'),
        DeclareLaunchArgument('offboard_delay', default_value='8.0'),
        DeclareLaunchArgument('lidar_range', default_value='16.0'),
        DeclareLaunchArgument('lidar_noise', default_value='0.0'),
        DeclareLaunchArgument('rear_blind_deg', default_value='0'),
        DeclareLaunchArgument('indoor_mode', default_value='auto', choices=['auto', 'true', 'false'],
                              description='Use RF2O laser odometry in the port'),
        DeclareLaunchArgument('gyro_aid', default_value='true', choices=['true', 'false'],
                              description='Use gyro-aligned rf2o displacement for indoor SITL only'),
        DeclareLaunchArgument('px4_sitl', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('px4_dir', default_value=str(Path.home()/'PX4-Autopilot')),
        DeclareLaunchArgument('xrce_port', default_value='8896'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=start)])
