"""Standalone G1 Gazebo preview, without navigation or ROS bridges."""
from pathlib import Path
from runpy import run_path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, OpaqueFunction, EmitEvent
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown


def generate_launch_description():
    share = Path(get_package_share_directory('usv_sim'))
    here = share/'launch'
    tmp = tempfile.TemporaryDirectory(prefix='usv_basin_')
    folder = Path(tmp.name)
    tree = ET.parse(share/'worlds/survey_pair.sdf')
    world = tree.find('world')
    world.set('name', 'basin')
    run_path(str(here/'basin.py'))['populate'](world, share, folder)
    path = folder/'basin.sdf'
    tree.write(path)
    gui = (share/'config/harbor_gui.config').read_text()
    config = path.with_suffix('.config')
    config.write_text(gui.replace('@WIDTH@', '1360').replace('@HEIGHT@', '920')
                    .replace('@CAMERA@', '6 -27 29.5 0 0.948 1.789'))
    gz = ExecuteProcess(cmd=['gz', 'sim', '-r', '--gui-config', str(config), str(path)],
                        output='screen')
    return LaunchDescription([
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda ctx: tmp.cleanup())])),
        RegisterEventHandler(OnProcessExit(target_action=gz, on_exit=[
            EmitEvent(event=Shutdown(reason='Gazebo closed'))])),
        gz])
