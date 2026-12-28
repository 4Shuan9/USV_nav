"""G5: one 1.8 m survey vessel in the common G1 basin."""
from pathlib import Path
from runpy import run_path
import tempfile
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnShutdown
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
    model.find('pose').text = '0 0 0 0 0 0'
    # Low, virtual horizontal scan plane to detect floating objects below the roof.
    laser = model.find("link/sensor[@type='gpu_lidar']")
    laser.find('pose').text = '0 0 0.28 0 0 0'
    ET.SubElement(laser.find('lidar'), 'visibility_mask').text = '1'
    for visual in model.findall('link/visual'):
        ET.SubElement(visual, 'visibility_flags').text = '2'


def start(context):
    boat = LaunchConfiguration('boat').perform(context)
    indoor = LaunchConfiguration('indoor_mode').perform(context) == 'true'
    sitl = LaunchConfiguration('px4_sitl').perform(context) == 'true'
    indoor = indoor and not sitl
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
    view = yaml.safe_load((share/'config/sensors.rviz').read_text())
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
                     bridge_remappings=odom_remaps,
                     camera='5 -19 26 0 0.923 1.828', view_file=rviz, rviz_namespace=boat)
    radius = round(SCALE*(.38**2+beam**2)**.5+.03, 3)
    guard = Node(package='usv_sim', executable='port_traffic.py', namespace=boat,
                 parameters=[{'use_sim_time': True, 'radius': radius, **routes}], output='screen')
    nodes = nav['navigation'](boat, radius,
                              beam, share/'config', folder, False, scale=SCALE, waypoints=True, px4_sitl=sitl)
    localization = []
    if indoor:
        # sensor_frames broadcasts odom -> base_link from the active odometry topic.
        rf2o = Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
                    name='rf2o_laser_odometry', namespace=boat, output='screen',
                    parameters=[{
                        'use_sim_time': True, 'laser_scan_topic': f'/{boat}/scan',
                        'odom_topic': f'/{boat}/odom', 'publish_tf': False,
                        'base_frame_id': f'{boat}/base_link', 'odom_frame_id': 'odom',
                        'init_pose_from_topic': '', 'freq': 10.0,
                    }])
        localization.append(TimerAction(period=2., actions=[rf2o]))
    if sitl:
        propulsion = px4['sitl_actions'](
            folder, boat, model_file, LaunchConfiguration('px4_dir').perform(context),
            int(LaunchConfiguration('xrce_port').perform(context)))
    else:
        propulsion = controls((boat,), model_file, [('cmd_vel', 'guarded_cmd_vel')])
    return [RegisterEventHandler(OnShutdown(on_shutdown=[
                OpaqueFunction(function=lambda ctx: tmp.cleanup())])),
            *launch.entities, *localization, guard,
            *propulsion,
            TimerAction(period=4., actions=nodes)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('boat', choices=['catamaran', 'monohull']),
        DeclareLaunchArgument('indoor_mode', default_value='true', choices=['true', 'false'],
                              description='Use RF2O laser odometry in the port'),
        DeclareLaunchArgument('px4_sitl', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('px4_dir', default_value=str(Path.home()/'PX4-Autopilot')),
        DeclareLaunchArgument('xrce_port', default_value='8896'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=start)])
