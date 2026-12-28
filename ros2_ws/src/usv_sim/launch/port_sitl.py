"""PX4 Boat SITL integration for the existing port scene."""
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def add_px4_sensors(world, model, boat):
    ET.SubElement(world, 'magnetic_field').text = '6e-06 2.3e-05 -4.2e-05'
    base = model.find("link[@name='base_link']")
    for kind, name, suffix, rate in (
        ('imu', 'imu_sensor', 'imu', 250),
        ('navsat', 'navsat_sensor', 'navsat', 10),
        ('magnetometer', 'magnetometer_sensor', 'magnetometer', 100),
        ('air_pressure', 'air_pressure_sensor', 'air_pressure', 50),
    ):
        sensor = ET.SubElement(base, 'sensor', name=name, type=kind)
        sensor.extend([
            ET.fromstring('<always_on>true</always_on>'),
            ET.fromstring(f'<update_rate>{rate}</update_rate>'),
            ET.fromstring(f'<topic>/world/basin/model/{boat}/link/base_link/sensor/{name}/{suffix}</topic>'),
            ET.fromstring(f'<gz_frame_id>{boat}/{name}</gz_frame_id>'),
        ])
        # Slight noise keeps PX4's sensor voters from treating constant samples as stale.
        noise_fields = {
            'imu': [('angular_velocity', .00087), ('linear_acceleration', .0064)],
            'magnetometer': [('', .0001)],
            'air_pressure': [('pressure', 3.)],
        }
        if kind in noise_fields:
            block = ET.SubElement(sensor, kind)
            for field, deviation in noise_fields[kind]:
                parent = ET.SubElement(block, field) if field else block
                axes = ('x', 'y', 'z') if kind != 'air_pressure' else (None,)
                for axis in axes:
                    dest = ET.SubElement(parent, axis) if axis else parent
                    dest.append(ET.fromstring(
                        f'<noise type="gaussian"><stddev>{deviation}</stddev></noise>'))
    for kind, system in [('magnetometer', 'Magnetometer'), ('air-pressure', 'AirPressure')]:
        ET.SubElement(world, 'plugin', filename=f'gz-sim-{kind}-system',
                      name=f'gz::sim::systems::{system}')


def sitl_actions(folder, boat, model_file, px4_dir, port):
    build = Path(px4_dir).expanduser().resolve() / 'build' / 'px4_sitl_default'
    agent = shutil.which('MicroXRCEAgent')
    if not (build/'bin/px4').is_file() or not agent:
        raise RuntimeError('PX4 SITL build and MicroXRCEAgent are required')
    root = folder/'px4'
    root.mkdir()
    env = {
        'PX4_SYS_AUTOSTART': '1070', 'PX4_SIMULATOR': 'gz',
        'PX4_GZ_STANDALONE': '1', 'PX4_GZ_WORLD': 'basin', 'PX4_GZ_MODEL_NAME': boat,
        'PX4_UXRCE_DDS_NS': 'port_sitl', 'PX4_UXRCE_DDS_PORT': str(port),
        'PX4_PARAM_UXRCE_DDS_SYNCT': '0',
        # The Gazebo command loop has no physical ESC arming telemetry.
        'PX4_PARAM_FD_ESCS_EN': '0',
        'PX4_PARAM_SIM_GZ_EN': '1', 'PX4_PARAM_SIM_GZ_EC_FUNC1': '101',
        'PX4_PARAM_SIM_GZ_EC_FUNC2': '102', 'PX4_PARAM_SIM_GZ_EC_MIN1': '100',
        'PX4_PARAM_SIM_GZ_EC_MIN2': '100', 'PX4_PARAM_SIM_GZ_EC_MAX1': '1000',
        'PX4_PARAM_SIM_GZ_EC_MAX2': '1000',
        'PX4_PARAM_GND_THR_CRUISE': '0.22',
        'PX4_PARAM_GND_SPEED_I': '0.25', 'PX4_PARAM_GND_SPEED_P': '0.75', 'PX4_PARAM_COM_DISARM_PRFLT': '-1',
    }
    odometry = Node(package='usv_core', executable='px4_to_nav2',
                    parameters=[{'use_sim_time': True}],
                    remappings=[('/fmu/out/vehicle_odometry', '/port_sitl/fmu/out/vehicle_odometry'),
                                ('/odom', f'/{boat}/px4_odom'), ('/tf', f'/{boat}/px4_raw_tf')])
    command = Node(package='usv_core', executable='cmd_vel_to_px4',
                   parameters=[{'use_sim_time': True, 'coeff_x': 1.0,
                                'min_vel_x': 0.0, 'min_vel_y': .015,
                                'max_vel_x': .75, 'coeff_y': .75}],
                   remappings=[('/cmd_vel', f'/{boat}/sitl_cmd_vel'),
                               ('/fmu/out/vehicle_status', '/port_sitl/fmu/out/vehicle_status_v1'),
                               *[(f'/fmu/in/{key}', f'/port_sitl/fmu/in/{key}')
                                 for key in ('vehicle_command', 'offboard_control_mode',
                                             'trajectory_setpoint')]])
    adapter = Node(package='usv_sim', executable='port_px4_io.py', namespace=boat,
                   parameters=[{'use_sim_time': True, 'model_file': str(model_file)}],
                   output='screen')
    return [ExecuteProcess(cmd=[agent, 'udp4', '-p', str(port)], output='screen'),
            ExecuteProcess(cmd=[str(build/'bin/px4'), '-d', '-i', '0', '-w', str(root),
                                str(build/'etc')],
                           cwd=str(root), additional_env=env, output='screen'),
            odometry, adapter, TimerAction(period=8., actions=[command])]
