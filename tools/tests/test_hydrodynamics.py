#!/usr/bin/python3
"""Calm-water regression. Temporary worlds are removed on exit."""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.double_pb2 import Double

root = Path(__file__).resolve().parents[2]/'sim'
names = ('catamaran_750', 'monohull_750')
os.environ.update(GZ_PARTITION=f'test_bplus_{os.getpid()}', GZ_IP='127.0.0.1',
                  GZ_SIM_RESOURCE_PATH=str(root/'models'), SDF_PATH=str(root/'models'))
paths = os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '').split(os.pathsep)
local = root.parent/'ros2_ws/install/usv_sim/lib'
if local.is_dir():
    paths.insert(0, str(local))
if not any((Path(d)/'libusv_thruster_response.so').is_file() for d in paths if d):
    raise SystemExit('Build usv_sim first: colcon build --packages-select usv_sim')
os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join(filter(None, paths))

node = Node()
samples = {n: [] for n in names}
pubs = {n: [node.advertise(f'/model/{n}/joint/motor_{side}_joint/cmd_thrust', Double)
            for side in ('port', 'stbd')] for n in names}


def observe(msg):
    t = msg.header.stamp.sec + msg.header.stamp.nsec*1e-9
    for p in msg.pose:
        if p.name in samples:
            q = p.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            tilt = math.acos(np.clip(1-2*(q.x*q.x+q.y*q.y), -1, 1))
            samples[p.name].append((t, p.position.x, p.position.y, p.position.z, yaw, tilt))


node.subscribe(Pose_V, '/world/survey_pair/dynamic_pose/info', observe)


def cruise(n):
    """Feedforward command for 0.6 m/s at the configured steady drag."""
    model = ET.parse(root/'models'/n/'model.sdf')
    hydro = model.find("model/plugin[xU]")
    motor = model.find("model/plugin[deadband]")
    d, limit = (float(motor.findtext(k)) for k in ('deadband', 'limit'))
    force = -(.6*float(hydro.findtext('xU'))+.36*float(hydro.findtext('xUabsU')))/2
    return d+force*(limit-d)/limit


def run(proc):
    deadline = time.monotonic()+180

    def check():
        if proc.poll() is not None or time.monotonic() > deadline:
            raise RuntimeError('Gazebo exited or telemetry timed out')
        time.sleep(.003)

    while not all(samples.values()):
        check()

    def now():
        return min(v[-1][0] for v in samples.values())

    def phase(seconds, commands):
        start = now()
        last = -1
        while now()-start < seconds:
            if now()-last >= .02:
                last = now()
                for n in names:
                    cmd = commands(n)
                    if cmd is not None:
                        for pub, u in zip(pubs[n], cmd):
                            pub.publish(Double(data=float(u)))
            check()
        return start

    def zero(n):
        return 0, 0

    phase(2, zero)
    dead = phase(1, lambda n: (.1, .1))
    forward = {n: (cruise(n),)*2 for n in names}
    straight = phase(8, forward.get)
    coast = phase(8, zero)
    circle = phase(36, lambda n: (.4, 4.6))
    phase(9, zero)
    phase(6, lambda n: (2.5, 2.5))
    ref = {n: samples[n][-1][4] for n in names}
    crossings = {n: [] for n in names}

    def zig(n):
        delta = math.remainder(samples[n][-1][4]-ref[n], 2*math.pi)
        sign = (-1)**len(crossings[n])
        if sign*delta >= math.radians(10):
            crossings[n].append(now())
            sign *= -1
        return 2.5-1.8*sign, 2.5+1.8*sign

    phase(16, zig)
    phase(8, zero)
    phase(4, lambda n: (-2., -2.))
    cut = phase(8, lambda n: None)
    failed = []
    for n in names:
        a = np.asarray(samples[n])
        t, x, y, z, yaw, tilt = a.T
        yaw = np.unwrap(yaw)

        def pos(s):
            return np.array([np.interp(s, t, x), np.interp(s, t, y)])

        def travel(s, end):
            return np.linalg.norm(pos(end)-pos(s))

        speed = travel(coast-1, coast)
        glide = travel(coast, coast+8)
        turn = (t >= circle+5) & (t < circle+35)
        angle = np.degrees(np.ptp(yaw[turn]))
        rate = np.degrees(np.polyfit(t[turn], yaw[turn], 1)[0])
        cx, cy, _ = np.linalg.lstsq(np.c_[2*x[turn], 2*y[turn], np.ones(sum(turn))],
                                    x[turn]**2+y[turn]**2, rcond=None)[0]
        radius = np.mean(np.hypot(x[turn]-cx, y[turn]-cy))
        heading = np.interp(cut, t, yaw)
        backing = np.dot(pos(cut)-pos(cut-1), [np.cos(heading), np.sin(heading)])
        peak = np.degrees(max(tilt))
        switches = len(crossings[n])
        print(f'{n} speed={speed:.3f} m/s coast8={glide:.3f} m radius={radius:.3f} m '
              f'yaw={rate:.2f} deg/s arc={angle:.1f} deg zig={switches} reverse={backing:.3f} m/s tilt={peak:.2f} deg', flush=True)
        checks = dict(finite=np.isfinite(a).all(), trim=peak < 5 and max(abs(z)) < .03,
                      deadband=travel(dead, straight) < .01, speed=abs(speed-.6) < .03,
                      coast=.1 < glide < 2, circle=angle >= 360 and rate > 0 and .1 < radius < 5,
                      zigzag=switches >= 4, reverse=backing < -.1, timeout=travel(cut+7, cut+7.9) < .03)
        failed.extend((n,k) for k,v in checks.items() if not v)
    if failed:
        raise RuntimeError(f'Failed checks: {failed}')


with tempfile.TemporaryDirectory(prefix='test_bplus_') as folder:
    world = ET.parse(root/'worlds/survey_pair.sdf')
    world.find('world/physics/real_time_factor').text = '2.5'
    for i, pose in enumerate(world.findall('world/include/pose')):
        pose.text = f'0 {10 if i==0 else -10} 0 .001 -.001 0'
    path = Path(folder)/'test_bplus.sdf'
    world.write(path)
    proc = subprocess.Popen(['gz', 'sim', '-s', '-r', str(path)], start_new_session=True)
    try:
        run(proc)
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(6)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
