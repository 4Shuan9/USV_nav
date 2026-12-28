"""Twin USV sensors. Compose the installed B+ models without changing the physics tests."""
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler,
                            EmitEvent, OpaqueFunction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BOATS = ('catamaran_750', 'monohull_750')
CHANNELS = {'scan': ('sensor_msgs/msg/LaserScan', 'LaserScan'),
            'imu': ('sensor_msgs/msg/Imu', 'IMU'),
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


def scene(share, path, environment=None, selected=None):
    tree = ET.parse(share/'worlds/survey_pair.sdf')
    tree.getroot().set('version', '1.10')
    world = tree.find('world')
    world.append(ET.fromstring("""<spherical_coordinates>
        <surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
        <latitude_deg>24.5</latitude_deg><longitude_deg>118.1</longitude_deg>
        <elevation>0</elevation><heading_deg>0</heading_deg></spherical_coordinates>"""))
    for kind, cls in [('sensors','Sensors'), ('imu','Imu'), ('navsat','NavSat')]:
        p = ET.SubElement(world, 'plugin', filename=f'gz-sim-{kind}-system',
                          name=f'gz::sim::systems::{cls}')
        if kind == 'sensors':
            ET.SubElement(p, 'render_engine').text = 'ogre2'
    for inc in world.findall('include'):
        name = inc.findtext('uri').split('/')[-1]
        if selected and name != selected:
            world.remove(inc)
            continue
        model = ET.parse(share/'models'/name/'model.sdf').find('model')
        model.append(inc.find('pose'))
        instrument(model, name)
        world.remove(inc)
        world.append(model)
    if environment is not None:
        environment(world, share)
        tree.write(path)
        return
    # Survey targets, deliberately outside the B+ straight-ahead test lanes.
    for i, (x,y) in enumerate([(-1.65,-1.45),(-1.65,1.45),(.2,-1.85),(.2,1.85),
                               (2.1,-1.45),(2.1,1.45),(2.65,0)]):
        m = ET.SubElement(world, 'model', name=f'post_{i}')
        ET.SubElement(m,'static').text='true'
        ET.SubElement(m,'pose').text=f'{x} {y} 0 0 0 0'
        link=ET.SubElement(m,'link',name='post')
        for j,(z,h,r,color) in enumerate([(.19,.5,.125,'0.95 0.32 0.04'),
                                           (.48,.08,.126,'0.97 0.97 0.89'),
                                           (.55,.06,.125,'0.95 0.32 0.04')]):
            link.append(ET.fromstring(f"""<visual name="band_{j}"><pose>0 0 {z} 0 0 0</pose>
                <geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
                <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>"""))
        link.append(ET.fromstring("""<collision name="body"><pose>0 0 .26 0 0 0</pose>
            <geometry><cylinder><radius>.125</radius><length>.64</length></cylinder></geometry></collision>"""))
    tree.write(path)


def generate_launch_description():
    return sensor_launch()


def sensor_launch(environment=None, camera='0.4 -2.27 3.20 0 0.95 1.5707963',
                  extra_channels=(), scale=None, selected=None, channels_for=None, view_file=None,
                  rviz_namespace=None, bridge_remappings=(), headless=False, separate_scan=False):
    share = Path(get_package_share_directory('usv_sim'))
    tmp = tempfile.TemporaryDirectory(prefix='usv_sensors_')
    path = Path(tmp.name)/'sensors.sdf'
    scene(share, path, environment, selected)
    gui = (share/'config/harbor_gui.config').read_text()
    gui_file = path.with_suffix('.config')
    gui_file.write_text(gui.replace('@WIDTH@', '830').replace('@HEIGHT@', '845')
                    .replace('@CAMERA@', camera))
    gz = ExecuteProcess(cmd=['gz','sim','-r', *(['-s'] if headless else ['--gui-config',str(gui_file)]),str(path)],output='screen')
    channels = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    for n in channels_for or BOATS:
        channels.extend(f'/{n}/{topic}@{ros}[gz.msgs.{msg}' for topic,(ros,msg) in CHANNELS.items()
                        if not (separate_scan and topic == "scan"))
    channels.extend(extra_channels)
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  name='usv_sensor_bridge', arguments=channels,
                  remappings=list(bridge_remappings), output='screen')
    frames = Node(package='usv_sim', executable='sensor_frames.py', arguments=[str(path)],
                  parameters=[{'use_sim_time':True}],output='screen')
    config = view_file or share/'config/sensors.rviz'
    if scale:
        view = config.read_text().replace('Scale: 102', f'Scale: {scale}')
        config = path.with_suffix('.rviz')
        config.write_text(view)
    rviz = Node(package='rviz2', executable='rviz2', namespace=rviz_namespace, arguments=['-d',str(config)],
                parameters=[{'use_sim_time':True}],condition=IfCondition(LaunchConfiguration('rviz')))
    return LaunchDescription([
        DeclareLaunchArgument('rviz',default_value='true'),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda ctx:tmp.cleanup())])),
        RegisterEventHandler(OnProcessExit(target_action=gz,on_exit=[EmitEvent(event=Shutdown(reason='Gazebo closed'))])),
        gz, bridge, frames, rviz])
