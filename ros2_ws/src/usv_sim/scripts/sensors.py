"""Build the harbor sensor suite and Gazebo bridges."""
import xml.etree.ElementTree as ET

from launch.actions import ExecuteProcess, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

CHANNELS = {'imu': ('sensor_msgs/msg/Imu', 'IMU'),
            'gps/fix': ('sensor_msgs/msg/NavSatFix', 'NavSat'),
            'odom': ('nav_msgs/msg/Odometry', 'Odometry')}


def instrument(model, name):
    base = model.find("link[@name='base_link']")
    def xyz(part):
        return ' '.join(base.find(f"visual[@name='{part}']/pose").text.split()[:3])
    x, y, z = xyz('radar_foot').split()
    laser = f'{x} {y} {float(z)+.021:.6f}'
    for kind, frame, topic, rate, pos in [
            ('gpu_lidar', 'laser_link', 'scan', 10, laser),
            ('imu', 'imu_link', 'imu', 100, '0 0 0'),
            ('navsat', 'gps_link', 'gps/fix', 5, xyz('gps_cap'))]:
        sensor = ET.SubElement(base, 'sensor', name=frame, type=kind)
        for key, value in [('pose', pos+' 0 0 0'), ('topic', f'/{name}/{topic}'),
                           ('gz_frame_id', f'{name}/{frame}'), ('update_rate', str(rate)),
                           ('always_on', 'true')]:
            ET.SubElement(sensor, key).text = value
        if kind == 'gpu_lidar':
            sensor.append(ET.fromstring("""<lidar><scan><horizontal>
                <samples>720</samples><resolution>1</resolution>
                <min_angle>-3.14159265359</min_angle><max_angle>3.13286600733</max_angle>
                </horizontal></scan><range><min>0.08</min><max>16</max>
                <resolution>0.01</resolution></range></lidar>"""))
    model.append(ET.fromstring(f"""<plugin filename="gz-sim-odometry-publisher-system"
        name="gz::sim::systems::OdometryPublisher">
        <dimensions>3</dimensions><odom_publish_frequency>50</odom_publish_frequency>
        <odom_frame>odom</odom_frame><robot_base_frame>{name}/base_link</robot_base_frame>
        <odom_topic>/{name}/odom</odom_topic><tf_topic>/{name}/pose_tf</tf_topic>
        </plugin>"""))


def scene(share, path, environment, selected):
    tree = ET.parse(share/'worlds/survey_pair.sdf')
    tree.getroot().set('version', '1.10')
    world = tree.find('world')
    world.append(ET.fromstring("""<spherical_coordinates>
        <surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
        <latitude_deg>24.5</latitude_deg><longitude_deg>118.1</longitude_deg>
        <elevation>0</elevation><heading_deg>0</heading_deg></spherical_coordinates>"""))
    for kind, cls in [('sensors', 'Sensors'), ('imu', 'Imu'), ('navsat', 'NavSat'),
                      ('apply-link-wrench', 'ApplyLinkWrench')]:
        p = ET.SubElement(world, 'plugin', filename=f'gz-sim-{kind}-system',
                          name=f'gz::sim::systems::{cls}')
        if kind == 'sensors':
            ET.SubElement(p, 'render_engine').text = 'ogre2'
    for inc in world.findall('include'):
        name = inc.findtext('uri').split('/')[-1]
        if name != selected:
            world.remove(inc)
            continue
        model = ET.parse(share/'models'/name/'model.sdf').find('model')
        model.append(inc.find('pose'))
        instrument(model, name)
        world.remove(inc)
        world.append(model)
    environment(world, share)
    tree.write(path)


def sensor_actions(share, folder, boat, environment, selected, traffic, remappings, headless):
    path = folder/'sensors.sdf'
    scene(share, path, environment, selected)
    camera = '5 -19 26 0 0.923 1.828'
    gui = (share/'worlds/gui.config').read_text()
    gui_file = path.with_suffix('.config')
    gui_file.write_text(gui.replace('@WIDTH@', '920').replace('@HEIGHT@', '845')
                        .replace('@CAMERA@', camera).replace('@BOAT@', boat))
    gz = ExecuteProcess(cmd=['gz','sim','-r', *(['-s'] if headless else ['--gui-config',str(gui_file)]),str(path)],output='screen')
    channels = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    channels.extend(f'/{boat}/{topic}@{ros}[gz.msgs.{msg}' for topic, (ros, msg) in CHANNELS.items())
    channels.extend(f'/{name}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' for name in traffic)
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  name='usv_sensor_bridge', arguments=channels,
                  remappings=remappings, output='screen')
    frames = Node(package='usv_sim', executable='sensor_frames.py', arguments=[str(path)],
                  parameters=[{'use_sim_time':True}],output='screen')
    return [
        RegisterEventHandler(OnProcessExit(target_action=gz,on_exit=[EmitEvent(event=Shutdown(reason='Gazebo closed'))])),
        gz, bridge, frames]
