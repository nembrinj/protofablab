#!/usr/bin/env python3
"""Read-only ROS diagnostic; leave robot stationary, Mapping on, no motion."""
import argparse
from collections import defaultdict
import math
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan, Imu, JointState
from tf2_msgs.msg import TFMessage


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def timestamp(h):
    return h.stamp.sec+h.stamp.nanosec/1e9


def delta(a,b):
    return math.dist(a[:2],b[:2]), abs(math.degrees(math.atan2(math.sin(a[2]-b[2]),math.cos(a[2]-b[2]))))


class Check(Node):
    def __init__(self):
        super().__init__('ballmate_localization_diagnostic')
        self.samples=defaultdict(list)
        self.edges=defaultdict(set)
        self.sources=defaultdict(set)
        self.map_info=None
        self.scan_info=None
        self.create_subscription(Odometry,'/odom',self.odom,qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data)
        self.create_subscription(Imu,'/imu',lambda m:self.add('/imu',m.header),qos_profile_sensor_data)
        self.create_subscription(JointState,'/joint_states',lambda m:self.add('/joint_states',m.header),qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid,'/map',self.map,QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(TFMessage,'/tf',self.tf,qos_profile_sensor_data)
        self.create_subscription(TFMessage,'/tf_static',self.static_tf,QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def add(self,name,header,pose=None):
        self.samples[name].append((timestamp(header),time.time(),pose))

    def odom(self,m):
        p,q=m.pose.pose.position,m.pose.pose.orientation
        self.add('/odom',m.header,(p.x,p.y,yaw(q)))

    def scan(self,m):
        self.add('/scan',m.header)
        self.scan_info=(m.header.frame_id,len(m.ranges),m.range_min,m.range_max,m.scan_time)

    def map(self,m):
        self.add('/map',m.header)
        self.map_info=(m.header.frame_id,m.info.width,m.info.height,m.info.resolution)

    def tf(self,m,info):
        gid=bytes(info.publisher_gid).hex() if hasattr(info,'publisher_gid') else bytes(info.get('publisher_gid',b'')).hex()
        for t in m.transforms:
            parent,child=t.header.frame_id,t.child_frame_id
            edge=f'{parent} -> {child}'
            self.edges[child].add(parent)
            if gid:
                self.sources[edge].add(gid)
            if parent in ('map','odom'):
                p,q=t.transform.translation,t.transform.rotation
                self.add('TF '+edge,t.header,(p.x,p.y,yaw(q)))

    def static_tf(self,m,info):
        gid=bytes(info.publisher_gid).hex() if hasattr(info,'publisher_gid') else bytes(info.get('publisher_gid',b'')).hex()
        for t in m.transforms:
            parent,child=t.header.frame_id,t.child_frame_id
            self.edges[child].add(parent)
            if gid:
                self.sources[f'{parent} -> {child}'].add(gid)

    def report(self):
        print('\n=== ROS NODES ===')
        for name,ns in sorted(self.get_node_names_and_namespaces()):
            print(ns.rstrip('/')+'/'+name)
        print('\n=== PUBLISHERS (GID identifies each endpoint) ===')
        names={}
        for topic in ('/scan','/odom','/map','/tf','/tf_static','/imu','/joint_states','/cmd_vel','/clock'):
            pubs=self.get_publishers_info_by_topic(topic)
            print(f'{topic}: {len(pubs)}')
            for p in pubs:
                gid=bytes(p.endpoint_gid).hex()
                name=p.node_namespace.rstrip('/')+'/'+p.node_name
                names[gid]=name
                print(' ',name,gid)
        print('\n=== DATA ===')
        print('Map (frame,width,height,resolution):',self.map_info)
        print('Scan (frame,ranges,min,max,scan time):',self.scan_info)
        for topic in ('/scan','/odom','/map','/imu','/joint_states',*sorted(k for k in self.samples if k.startswith('TF '))):
            samples=self.samples[topic]
            if not samples:
                print(topic,': NO DATA');continue
            ages=[arrival-stamp for stamp,arrival,_ in samples]
            intervals=[b[1]-a[1] for a,b in zip(samples,samples[1:])]
            backwards=sum(b[0]<a[0]-.005 for a,b in zip(samples,samples[1:]))
            hz=(len(samples)-1)/max(.001,samples[-1][1]-samples[0][1])
            print(f'{topic}: n={len(samples)}, rate={hz:.1f}Hz, stamp age min/median/max={min(ages):.3f}/{statistics.median(ages):.3f}/{max(ages):.3f}s, max receive gap={max(intervals,default=0):.3f}s, backwards stamps={backwards}')
            poses=[p for _,_,p in samples if p is not None]
            if poses:
                total=[delta(poses[0],p) for p in poses]
                steps=[delta(a,b) for a,b in zip(poses,poses[1:])]
                print(f'  max displacement={max(d[0] for d in total):.3f}m, yaw={max(d[1] for d in total):.1f}deg; max step={max((d[0] for d in steps),default=0):.3f}m / {max((d[1] for d in steps),default=0):.1f}deg')
        print('\n=== TF ownership ===')
        for child,parents in sorted(self.edges.items()):
            if len(parents)>1: print('CONFLICT: multiple parents for',child,parents)
        for edge,gids in sorted(self.sources.items()):
            print(edge,':',', '.join(names.get(g,g) for g in sorted(gids)), 'DUPLICATE EDGE' if len(gids)>1 else '')
        print('\nInterpret with robot stationary: /odom should be continuous; map -> odom can correct, but large repeated jumps require investigation. Multiple /tf publishers are normal; duplicate ownership of one edge is not.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=int,default=20)
    args=parser.parse_args()
    rclpy.init()
    node=Check()
    try:
        print(f'Listening for {args.seconds}s; no motion commands are published.',flush=True)
        end=time.monotonic()+max(5,args.seconds)
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.1)
        node.report()
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
