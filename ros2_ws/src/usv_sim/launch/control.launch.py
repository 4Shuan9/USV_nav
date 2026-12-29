"""Launch harbor control: Nav2 autonomous navigation (default) or interactive keyboard teleop."""
import os
from pathlib import Path
from runpy import run_path
import sys
import tempfile
import termios

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit, OnProcessIO, OnShutdown
from launch.events import Shutdown as ShutdownEvent
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_nav(boat, share, nav):
    beam, _ = nav['BOATS'][boat+'_750']
    scale = nav['SCALE']
    radius = nav['vessel_radius'](beam, scale)
    tmp = tempfile.TemporaryDirectory(prefix='usv_nav_')
    folder = Path(tmp.name)
    nodes = nav['navigation'](boat, radius, beam, share/'config', folder, scale)
    ready = Node(package='usv_sim', executable='port_ready.py', namespace=boat,
                 parameters=[{'use_sim_time': True}], output='screen')

    def on_ready_exit(event, ctx):
        if ctx.is_shutdown:
            return []
        return nodes if event.returncode == 0 else [Shutdown(reason='Harbor readiness failed')]

    return [
        LogInfo(msg=f'[usv_control] boat={boat} mode=nav'),
        RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=on_ready_exit)),
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda ctx: tmp.cleanup())])),
        ready,
    ]


def start_keyboard(context, boat):
    folder = tempfile.TemporaryDirectory(prefix='usv_kbd_')
    fifo = Path(folder.name)/'keys'
    os.mkfifo(fifo, 0o600)
    writer = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)
    loop = context.asyncio_loop
    state = {'reader': False, 'closed': False, 'term': None}

    node = Node(package='usv_core', executable='keyboard_to_px4',
                parameters=[{'boat': boat, 'input_fifo': str(fifo)}],
                output='log', emulate_tty=False)

    def display_stdout(event):
        sys.stdout.write(event.text.decode(errors='replace'))
        sys.stdout.flush()

    def display_stderr(event):
        sys.stderr.write(event.text.decode(errors='replace'))
        sys.stderr.flush()

    def forward():
        try:
            data = os.read(sys.stdin.fileno(), 4096)
            if data:
                os.write(writer, data)
            elif state['reader']:
                loop.remove_reader(sys.stdin.fileno())
                state['reader'] = False
        except (OSError, ValueError):
            if state['reader']:
                loop.remove_reader(sys.stdin.fileno())
                state['reader'] = False

    def started(_event, _ctx):
        if not sys.stdin.isatty():
            print('[usv_control] stdin is not a TTY; keyboard input unavailable.')
            return
        try:
            fd = sys.stdin.fileno()
            orig = termios.tcgetattr(fd)
            raw = termios.tcgetattr(fd)
            raw[3] &= ~(termios.ICANON | termios.ECHO | termios.ISIG)
            raw[0] &= ~(termios.IXON | termios.ICRNL)
            termios.tcsetattr(fd, termios.TCSANOW, raw)
            state['term'] = orig
            loop.add_reader(fd, forward)
            state['reader'] = True
        except (OSError, ValueError, termios.error):
            print('[usv_control] failed to configure interactive terminal.')

    def close(_event, _ctx):
        if state['closed']:
            return
        state['closed'] = True
        if state['reader']:
            try:
                loop.remove_reader(sys.stdin.fileno())
            except (OSError, ValueError):
                pass
            state['reader'] = False
        if state['term'] is not None:
            try:
                termios.tcsetattr(sys.stdin.fileno(), termios.TCSANOW, state['term'])
            except (OSError, ValueError, termios.error):
                pass
            state['term'] = None
        os.close(writer)
        folder.cleanup()

    return [
        LogInfo(msg=f'[usv_control] boat={boat} mode=keyboard'),
        RegisterEventHandler(OnProcessIO(target_action=node,
                                         on_stdout=display_stdout,
                                         on_stderr=display_stderr)),
        RegisterEventHandler(OnShutdown(on_shutdown=close)),
        RegisterEventHandler(OnProcessExit(target_action=node,
                                           on_exit=[EmitEvent(event=ShutdownEvent(reason='Keyboard control exited'))])),
        node,
        OpaqueFunction(function=lambda ctx: started(None, ctx)),
    ]


def start(context):
    mode = LaunchConfiguration('mode').perform(context)
    share = Path(get_package_share_directory('usv_sim'))
    nav = run_path(str(share/'scripts/navigation.py'))
    boat = nav['resolve_boat'](LaunchConfiguration('boat').perform(context))
    if mode == 'keyboard':
        return start_keyboard(context, boat)
    return start_nav(boat, share, nav)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='nav', choices=['nav', 'keyboard'],
                              description='Control mode: nav (autonomous Nav2) or keyboard (teleop)'),
        DeclareLaunchArgument('boat', default_value='auto', choices=['auto', 'catamaran', 'monohull']),
        OpaqueFunction(function=start)])
