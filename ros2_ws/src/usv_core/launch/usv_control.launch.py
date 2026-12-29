"""Hardware only. Mode selection and arming remain with the operator."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('status_topic', default_value='/fmu/out/vehicle_status_v1'),
        DeclareLaunchArgument('turn_surge_bias', default_value='0.15'),
        Node(package='usv_core', executable='cmd_vel_to_px4', output='screen',
             parameters=[{'differential_drive': False, 'sitl_auto_start': False,
                          'turn_surge_bias': ParameterValue(LaunchConfiguration('turn_surge_bias'), value_type=float)}],
             remappings=[('/fmu/out/vehicle_status', LaunchConfiguration('status_topic'))])
    ])
