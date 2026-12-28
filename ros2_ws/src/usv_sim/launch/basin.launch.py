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
    gui = Path('/usr/share/gz/gz-sim8/gui/gui.config').read_text()
    gui = gui[gui.index('<!-- Quick start'):].split('<plugin filename="Shapes"')[0]
    gui = gui.replace('1000</width>', '1360</width>').replace('845</height>', '920</height>')
    gui = gui.replace('-6 0 6 0 0.5 0', '6 -27 29.5 0 0.948 1.789')
    config = folder/'basin.config'
    config.write_text(gui)
    gz = ExecuteProcess(cmd=['gz', 'sim', '-r', '--gui-config', str(config), str(path)],
                        output='screen')
    return LaunchDescription([
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda ctx: tmp.cleanup())])),
        RegisterEventHandler(OnProcessExit(target_action=gz, on_exit=[
            EmitEvent(event=Shutdown(reason='Gazebo closed'))])),
        gz])
