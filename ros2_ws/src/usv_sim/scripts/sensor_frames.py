#!/usr/bin/python3
"""Publish base and sensor transforms and an RViz overlay from the active scene."""
import math
import signal
import sys
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import Point, TransformStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


def pose(element, position, rotation):
    x,y,z,r,p,h = map(float, element.findtext('pose','0 0 0 0 0 0').split())
    position.x,position.y,position.z = x,y,z
    cr,cp,ch = (math.cos(a/2) for a in (r,p,h))
    sr,sp,sh = (math.sin(a/2) for a in (r,p,h))
    rotation.x = sr*cp*ch-cr*sp*sh
    rotation.y = cr*sp*ch+sr*cp*sh
    rotation.z = cr*cp*sh-sr*sp*ch
    rotation.w = cr*cp*ch+sr*sp*sh


def visual(part, frame, idx):
    m = Marker()
    m.header.frame_id = frame
    m.frame_locked = True
    m.ns, m.id = frame, idx
    pose(part, m.pose.position, m.pose.orientation)
    shape = part.find('geometry')[0]
    if shape.tag == 'mesh':
        m.type = Marker.MESH_RESOURCE
        m.mesh_resource = shape.findtext('uri').replace('model://','package://usv_sim/models/')
        m.scale.x,m.scale.y,m.scale.z = map(float, shape.findtext('scale','1 1 1').split())
    elif shape.tag == 'box':
        m.type = Marker.CUBE
        m.scale.x,m.scale.y,m.scale.z = map(float,shape.findtext('size').split())
    elif shape.tag == 'cylinder':
        m.type = Marker.CYLINDER
        m.scale.x = m.scale.y = 2*float(shape.findtext('radius'))
        m.scale.z = float(shape.findtext('length'))
    else:
        raise ValueError(shape.tag)
    rgba = part.findtext('material/diffuse','0.12 0.19 0.24 1')
    m.color.r,m.color.g,m.color.b,m.color.a = map(float,rgba.split())
    return m


class Frames(Node):
    def __init__(self, scene):
        super().__init__('usv_sensor_frames')
        self.dynamic = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        self.rays = self.create_publisher(Marker, "/usv/rays", 10)
        transforms = []
        markers = MarkerArray()
        models = ET.parse(scene).findall('world/model')
        harbor = any(m.get('name') == 'harbor' for m in models)
        self.ray_stride = 16 if harbor else 4
        for model in models:
            name = model.get('name')
            link = model.find("link[@name='base_link']")
            if name == 'harbor':
                for part in model.findall('link/collision'):
                    footprint = visual(part, 'odom', len(markers.markers))
                    footprint.ns = 'harbor'
                    footprint.pose.position.z = -.015
                    footprint.scale.z = .016
                    footprint.color.r, footprint.color.g, footprint.color.b = .11, .19, .24
                    markers.markers.append(footprint)
            elif name == 'crossing':
                self.create_subscription(Odometry, '/crossing/odom', self.odom, qos_profile_sensor_data)
                for idx, part in enumerate(model.findall('link/visual')):
                    markers.markers.append(visual(part, 'crossing/body', idx))
            if name.startswith('post_'):
                # Reference footprints are geometry, independent of the two scans.
                ring = visual(model.find('link/visual'), 'odom', len(markers.markers))
                ring.ns = 'survey_targets'
                pose(model,ring.pose.position,ring.pose.orientation)
                ring.scale.z = .012
                ring.color.r,ring.color.g,ring.color.b = .20,.29,.35
                markers.markers.append(ring)
            if link is None:
                continue
            base = name+'/base_link'
            self.create_subscription(Odometry, '/'+name+'/odom', self.odom, qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/'+name+'/scan', self.scan, qos_profile_sensor_data)
            for sensor in link.findall('sensor'):
                tf = TransformStamped()
                tf.header.frame_id = base
                tf.child_frame_id = sensor.findtext('gz_frame_id')
                pose(sensor,tf.transform.translation,tf.transform.rotation)
                transforms.append(tf)
            for i,part in enumerate(link.findall('visual')):
                markers.markers.append(visual(part,base,i))
            label = Marker()
            label.ns,label.id = 'labels',len(markers.markers)
            label.header.frame_id, label.frame_locked = base,True
            label.type = Marker.TEXT_VIEW_FACING
            label.text = name.split('_')[0].capitalize()
            label.pose.orientation.w = 1.
            label.pose.position.x = -.75
            label.scale.z = .16 if harbor else .126
            label.color.a = 1.
            rgb = (47,224,223) if name.startswith('catamaran') else (255,157,57)
            label.color.r,label.color.g,label.color.b = (v/255 for v in rgb)
            markers.markers.append(label)
        self.static.sendTransform(transforms)
        self.overlay = self.create_publisher(MarkerArray, '/usv/boats',
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.overlay.publish(markers)
        self.create_timer(2.,lambda:self.overlay.publish(markers))

    def scan(self, msg):
        # Draw a subset of finite returns in its original stamped sensor frame.
        rays = Marker()
        rays.header = msg.header
        rays.ns = msg.header.frame_id
        rays.type = Marker.LINE_LIST
        rays.pose.orientation.w = 1.
        rays.scale.x = .008
        rays.lifetime.nanosec = 350000000
        rays.color.a = .32
        rgb = (47,224,223) if rays.ns.startswith('catamaran') else (255,157,57)
        rays.color.r,rays.color.g,rays.color.b = (v/255 for v in rgb)
        for i in range(0,len(msg.ranges),self.ray_stride):
            r = msg.ranges[i]
            if msg.range_min <= r <= msg.range_max and math.isfinite(r):
                a = msg.angle_min + i*msg.angle_increment
                rays.points.extend([Point(), Point(x=r*math.cos(a),y=r*math.sin(a))])
        if rays.points:
            self.rays.publish(rays)

    def odom(self, msg):
        tf = TransformStamped()
        tf.header,tf.child_frame_id = msg.header,msg.child_frame_id
        p = msg.pose.pose.position
        tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z = p.x,p.y,p.z
        tf.transform.rotation = msg.pose.pose.orientation
        self.dynamic.sendTransform(tf)


if __name__ == '__main__':
    # Let an in-flight scan/odometry callback finish before closing DDS.
    stopping = False

    def request_stop(_signum, _frame):
        global stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Frames(remove_ros_args(sys.argv)[1])
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
