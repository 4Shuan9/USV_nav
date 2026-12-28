#!/usr/bin/python3
# TEMPORARY TEST — REMOVE BEFORE FREEZE
"""B+ demo using the same pair and propulsion as the installed simulation."""
import os, sys, time, signal, subprocess, select, termios, tty, tempfile
from pathlib import Path
import numpy as np

root = Path(__file__).resolve().parents[2]
names = ('catamaran_750', 'monohull_750')
check = '--check' in sys.argv
world = root/'worlds/survey_pair.sdf'
os.environ.update(GZ_PARTITION=f'test_lineup_{os.getpid()}', GZ_IP='127.0.0.1',
                  GZ_SIM_RESOURCE_PATH=str(root/'models'), SDF_PATH=str(root/'models'))
paths = os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '').split(os.pathsep)
local = root.parent/'ros2_ws/install/usv_sim/lib'
if local.is_dir():
    paths.insert(0, str(local))
if not any((Path(d)/'libusv_thruster_response.so').is_file() for d in paths if d):
    raise SystemExit('Build usv_sim first: colcon build --packages-select usv_sim')
os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join(filter(None, paths))


out = tempfile.TemporaryDirectory(prefix='test_boats_')
config = Path(out.name)/'test_gui.config'
gui = Path('/usr/share/gz/gz-sim8/gui/gui.config').read_text()
gui = gui[gui.index('<!-- Quick start'):].split('<plugin filename="Shapes"')[0]
gui = gui.replace('-6 0 6 0 0.5 0','-1.34 -0.85 1.92 0 0.76 0.46')
config.write_text(gui.replace('1000</width>', '1550</width>').replace('845</height>', '830</height>'))
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.double_pb2 import Double
node = Node()
latest = {}
def observe(msg):
    for p in msg.pose:
        if p.name in names:
            q = p.orientation
            yaw = np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            tilt = np.arccos(np.clip(1-2*(q.x*q.x+q.y*q.y),-1,1))
            latest[p.name] = (msg.header.stamp.sec+msg.header.stamp.nsec*1e-9,
                p.position.x,p.position.y,p.position.z,np.degrees(yaw),np.degrees(tilt))
node.subscribe(Pose_V,'/world/survey_pair/dynamic_pose/info',observe)
pubs = [[node.advertise(f'/model/{name}/joint/motor_{side}_joint/cmd_thrust',Double)
        for side in ('port','stbd')] for name in names]
forces = {'w':(2,2),'s':(-2,-2),'a':(-1.6,1.6),'d':(1.6,-1.6),' ':(0,0)}
def send(key,target=0):
    for i,pair in enumerate(pubs,1):
        for pub,f in zip(pair,forces[key if target in (0,i) else ' ']):
            pub.publish(Double(data=f))
steps = [(1.5,'w'),(4,' '),(5.5,'a'),(7,' '),(8.5,'d'),(10,' '),(11.5,'s'),(16,' ')]
def run():
    start,deadline,key,target = None,0,' ',0
    boot = time.monotonic()
    auto = True
    last = -1
    if not check:
        print('双艇演示 | TEMPORARY TEST | 1 双体艇   2 单体艇   3 两艇同步')
        print('W/S 前进倒车   A/D 左右转   空格停推   R 重演   Q 退出')
    while proc.poll() is None:
        if not check and select.select([sys.stdin],[],[],0)[0]:
            data = os.read(sys.stdin.fileno(),64).decode(errors='ignore').lower()
            for k in (' ' if '\x1b' in data else data):
                if k=='q': return
                if k in '123':
                    target = int(k)%3
                    k = ' '
                if k in forces or k=='r':
                    auto,start = k=='r',None
                    key,deadline = (k if k in forces else ' '), time.monotonic()+.4
        if len(latest)<2:
            if time.monotonic()-boot>30: raise RuntimeError('No pose stream')
            time.sleep(.05)
            continue
        t = latest[names[0]][0]
        if auto and t>=(4 if check else 8):
            start,auto=t,False
        if start is not None:
            dt=t-start
            key=next((k for end,k in steps if dt<end),' ')
            if dt>=steps[-1][0]:
                if check:return
                start=None
        elif time.monotonic()>deadline:key=' '
        send(key,target)
        if t-last>=.025:
            last=t
            if check:
                for name in names:print(name,round(t-start,3) if start else round(t-4,3),*latest[name],flush=True)
            else:
                print('\r'+['两艇同步','双体艇  ','单体艇  '][target]+'  '+key+'   '+'  '.join(
                    f'{title}  X {latest[n][1]:5.2f} m  航向 {latest[n][4]:6.1f}°' for n,title in zip(names,('双体艇','单体艇'))),end='',flush=True)
        time.sleep(.006)
    if check or proc.returncode: raise RuntimeError("Gazebo exited")
if not check:
    old=termios.tcgetattr(sys.stdin)
proc=subprocess.Popen(['gz','sim','-r']+(['-s'] if check else ['--gui-config',str(config)])+[str(world)],
                      start_new_session=True,stdin=subprocess.DEVNULL,stdout=sys.stderr)
try:
    if not check:tty.setcbreak(sys.stdin)
    for sig in (signal.SIGHUP,signal.SIGTERM):
        signal.signal(sig,lambda *_:sys.exit())
    run()
finally:
    if not check:termios.tcsetattr(sys.stdin,termios.TCSADRAIN,old)
    send(' ')
    if proc.poll() is None:
        os.killpg(proc.pid,signal.SIGINT)
        try:proc.wait(5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGKILL)
            proc.wait()
