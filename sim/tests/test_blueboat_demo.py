#!/usr/bin/python3
# TEMPORARY TEST — REMOVE BEFORE FREEZE
"""Stage B only. Launch an isolated Gazebo instance. No ROS, PX4 or hardware."""
import os
import select
import signal
import subprocess
import sys
import tempfile
import termios
import time
import tty
from pathlib import Path

SIM = Path(__file__).resolve().parents[1]
KEYS = {'w': (2, 2), 's': (-2, -2), 'a': (-1.6, 1.6), 'd': (1.6, -1.6), ' ': (0, 0)}
# End times in simulation seconds. R starts one forward / coast / turn / reverse cycle.
DEMO = [(1.4, 'w'), (3.6, ' '), (5.1, 'a'), (6.1, ' '),
        (7.6, 'd'), (9.2, ' '), (10.6, 's'), (14, ' ')]

def main():
    if not sys.stdin.isatty():
        sys.exit('Run this test in an interactive terminal.')
    os.environ.update(GZ_PARTITION=f'test_blueboat_{os.getpid()}', GZ_IP='127.0.0.1',
                      GZ_SIM_RESOURCE_PATH=str(SIM / 'models'))
    from gz.transport13 import Node
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.pose_v_pb2 import Pose_V
    node = Node()
    stamp = None

    def update(msg):
        nonlocal stamp
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9

    node.subscribe(Pose_V, '/world/calm_water/dynamic_pose/info', update)
    pubs = [node.advertise(f'/model/blueboat_750/joint/motor_{s}_joint/cmd_thrust', Double)
            for s in ('port', 'stbd')]

    def thrust(key):
        for pub, force in zip(pubs, KEYS[key]):
            pub.publish(Double(data=force))

    with tempfile.TemporaryDirectory(prefix='test_blueboat_') as tmp:
        gui = Path('/usr/share/gz/gz-sim8/gui/gui.config').read_text()
        gui = gui.split('<plugin filename="Shapes"')[0]
        gui = gui.replace('-6 0 6 0 0.5 0', '-0.60 -1.76 1.46 0 0.50 1.08')
        config = Path(tmp) / 'test_gui.config'
        config.write_text('<!-- TEMPORARY TEST — REMOVE BEFORE FREEZE -->\n' +
                          gui[gui.index('<!-- Quick start'):])
        old = termios.tcgetattr(sys.stdin)
        proc = subprocess.Popen(['gz','sim','-r','--gui-config',str(config),
                                 str(SIM / 'worlds/calm_water.sdf')],
                                stdin=subprocess.DEVNULL, start_new_session=True)
        try:
            tty.setcbreak(sys.stdin)
            print('BlueBoat 750 | TEMPORARY TEST | 在此终端按键')
            print('W 前进  S 后退  A 左转  D 右转  空格停推  R 演示  Q 退出')
            print('松键约 0.4 秒后停推，艇会惯性滑行。')
            key, deadline, start = ' ', 0, None
            auto = "--demo" in sys.argv
            while proc.poll() is None:
                if select.select([sys.stdin], [], [], .05)[0]:
                    ch = os.read(sys.stdin.fileno(), 64).decode(errors='ignore').lower()
                    if 'q' in ch:
                        break
                    if '\x1b' in ch:
                        ch = ' '
                    auto = False
                    for k in ch:
                        if k in KEYS:
                            start, key, deadline = None, k, time.monotonic()+.4
                        elif k == 'r' and stamp is not None:
                            start = stamp
                if auto and stamp is not None and stamp >= 8:
                    auto, start = False, stamp
                if start is not None:
                    elapsed = stamp - start
                    key = next((k for end,k in DEMO if elapsed < end), ' ')
                    if elapsed >= DEMO[-1][0] or elapsed < 0:
                        start, key = None, ' '
                elif time.monotonic() > deadline:
                    key = ' '
                thrust(key)
                print('\r'+('加载中' if stamp is None else '演示中' if start is not None else '手动  ')+
                      '   左桨 %+4.1f N   右桨 %+4.1f N   ' % KEYS[key], end='', flush=True)
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
            thrust(' ')
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()

if __name__ == '__main__':
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: sys.exit(0))
    main()
