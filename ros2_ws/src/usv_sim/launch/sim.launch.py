"""Launch the PX4 SITL Gazebo harbor simulation for one 1.8 m USV."""
from pathlib import Path
from runpy import run_path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def enlarge(model, boat, scale):
    """Froude similarity at constant density. Coefficients are simulation estimates."""
    model.set('name', boat)
    for mesh in model.findall('.//geometry/mesh'):
        if mesh.find('scale') is None:
            ET.SubElement(mesh, 'scale').text = '1 1 1'
    for pose in model.iter('pose'):
        values = pose.text.split()
        values[:3] = [str(float(v)*scale) for v in values[:3]]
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
                tag.text = ' '.join(str(float(v)*scale**exponent) for v in tag.text.split())
    for ns in model.findall('plugin/namespace'):
        ns.text = boat+'_drive'
    for sensor in model.findall('link/sensor'):
        sensor.find('topic').text = '/' + boat + '/' + sensor.findtext('topic').split('/',2)[2]
        sensor.find('gz_frame_id').text = boat+'/'+sensor.get('name')
    for key in ['robot_base_frame', 'odom_topic', 'tf_topic']:
        tag = model.find('plugin/'+key)
        tag.text = tag.text.replace(boat+'_750', boat)
    # PX4 GZBridge treats the default covariance topic as external vision.
    # Keep simulator truth off the EKF input.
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
    guard_on = LaunchConfiguration('traffic_guard').perform(context) == 'true'
    lidar_range = float(LaunchConfiguration('lidar_range').perform(context))
    if not 1 <= lidar_range <= 100:
        raise ValueError('lidar_range must be between 1 and 100 m')
    noise = float(LaunchConfiguration('lidar_noise').perform(context))
    blind = float(LaunchConfiguration('rear_blind_deg').perform(context))
    if not (0 <= noise <= 1 and 0 <= blind <= 180):
        raise ValueError('Invalid lidar_noise (0..1 m) or rear_blind_deg (0..180)')
    offboard_delay = float(LaunchConfiguration('offboard_delay').perform(context))
    if not 0 <= offboard_delay <= 120:
        raise ValueError('offboard_delay must be between 0 and 120 seconds')

    original = boat+'_750'
    share = Path(get_package_share_directory('usv_sim'))
    here = share/'scripts'
    tmp = tempfile.TemporaryDirectory(prefix='usv_port_')
    folder = Path(tmp.name)
    model_file = folder/'active.sdf'
    populate = run_path(str(here/'basin.py'))['populate']
    sensors = run_path(str(here/'sensors.py'))['sensor_actions']
    nav = run_path(str(here/'navigation.py'))
    px4 = run_path(str(here/'port_sitl.py'))
    scale = nav['SCALE']

    traffic = ('patrol_speedboat', 'shuttle_cabin')
    routes = {}

    def environment(world, assets):
        world.set('name', 'basin')
        buoyancy = world.find('plugin[graded_buoyancy]')
        for enabled in buoyancy.findall('enable'):
            buoyancy.remove(enabled)
        ET.SubElement(buoyancy, 'enable').text = boat+'::base_link'
        model = world.find(f"model[@name='{original}']")
        enlarge(model, boat, scale)
        sensor = model.find("link/sensor[@type='gpu_lidar']")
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

    beam, _ = nav['BOATS'][original]
    odom_remaps = [(f'/{boat}/odom', f'/{boat}/odom_ground_truth')]
    sensor_nodes = sensors(share, folder, boat, environment, original, traffic, odom_remaps,
                           headless=LaunchConfiguration('headless').perform(context) == 'true')
    radius = nav['vessel_radius'](beam, scale)
    guard = Node(package='usv_sim', executable='port_traffic.py', namespace=boat,
                 parameters=[{'use_sim_time': True, 'radius': radius, 'enabled': guard_on,
                              'own_topic': 'odom_ground_truth', **routes}], output='screen')
    propulsion = px4['sitl_actions'](
        folder, boat, model_file, LaunchConfiguration('px4_dir').perform(context),
        int(LaunchConfiguration('xrce_port').perform(context)), offboard_delay)

    nav['write_active_boat'](boat)

    def cleanup(_ctx):
        nav['clear_active_boat']()
        tmp.cleanup()

    return [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
            *sensor_nodes, guard, *propulsion]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('boat', default_value='catamaran', choices=['catamaran', 'monohull']),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('traffic_guard', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('offboard_delay', default_value='8.0'),
        DeclareLaunchArgument('lidar_range', default_value='16.0'),
        DeclareLaunchArgument('lidar_noise', default_value='0.0'),
        DeclareLaunchArgument('rear_blind_deg', default_value='0'),
        DeclareLaunchArgument('px4_dir', default_value=str(Path.home()/'PX4-Autopilot')),
        DeclareLaunchArgument('xrce_port', default_value='8896'),
        OpaqueFunction(function=start)])
