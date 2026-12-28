"""Coastal test basin with the existing dual-USV sensors and controllers."""
from pathlib import Path
from runpy import run_path


def generate_launch_description():
    here = Path(__file__).resolve().parent
    populate = run_path(str(here/'harbor.py'))['populate']
    sensor_launch = run_path(str(here/'sensors.launch.py'))['sensor_launch']
    controls = run_path(str(here/'control.launch.py'))['controller_actions']
    launch = sensor_launch(environment=populate, camera='-0.22 -3.88 6.02 0 0.995 1.44',
                           extra_channels=['/crossing/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
                           scale=53)
    for action in controls():
        launch.add_action(action)
    return launch
