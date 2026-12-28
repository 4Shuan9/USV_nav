"""Stage D: independent ROS 2 Twist controllers. Demo is opt-in."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sensors = Path(get_package_share_directory('usv_sim'))/'launch/sensors.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(sensors)),
                                 launch_arguments={'rviz': LaunchConfiguration('rviz')}.items()),
        *controller_actions()
    ])


def controller_actions(boats=('catamaran_750', 'monohull_750'), model_file=None, remaps=()):
    sim = [{'use_sim_time': True}]
    motors = [f'/model/{boat}/joint/motor_{side}_joint/cmd_thrust@std_msgs/msg/Float64]gz.msgs.Double'
              for boat in boats for side in ('port', 'stbd')]
    return [
        DeclareLaunchArgument('demo', default_value='false'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='usv_motor_bridge', arguments=motors, output='screen'),
        *[Node(package='usv_sim', executable='velocity_control.py', namespace=boat, remappings=list(remaps),
               parameters=sim + ([{"model_file": str(model_file)}] if model_file else []), output='screen') for boat in boats],
    ] + ([] if model_file else [
        Node(package='usv_sim', executable='control_demo.py', parameters=sim,
             condition=IfCondition(LaunchConfiguration('demo')), output='screen')
    ])
