#!/usr/bin/env python3
"""Read-only near-return diagnostic. Run on the robot while stopped."""
import argparse
from collections import defaultdict, deque
import csv
import math
import statistics
import time


def near_points(scan, transform, max_distance):
    """Return (beam angle, range, base x, base y, base bearing), metres/degrees."""
    t, q = transform.translation, transform.rotation
    # Full quaternion rotation of a point in the laser's XY plane.
    xx = 1 - 2*(q.y*q.y + q.z*q.z)
    xy = 2*(q.x*q.y - q.z*q.w)
    yx = 2*(q.x*q.y + q.z*q.w)
    yy = 1 - 2*(q.x*q.x + q.z*q.z)
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or r <= 0 or not scan.range_min <= r <= scan.range_max:
            continue
        a = scan.angle_min + i*scan.angle_increment
        lx, ly = r*math.cos(a), r*math.sin(a)
        x, y = t.x+xx*lx+xy*ly, t.y+yx*lx+yy*ly
        if math.hypot(x,y) <= max_distance:
            yield (math.degrees(math.atan2(math.sin(a),math.cos(a))), r, x, y,
                   math.degrees(math.atan2(y,x)))


def summarize(rows):
    bins = defaultdict(list)
    for seq, beam, r, x, y, bearing in rows:
        # Five-degree bins in the robot's frame (not the map's frame).
        b = int(math.floor((bearing+2.5)/5)*5)
        if b == 180: b = -180
        bins[b].append((seq, r, x, y))
    return sorted([(b,len({v[0] for v in vs}),statistics.median(v[1] for v in vs),
                    statistics.median(v[2] for v in vs),statistics.median(v[3] for v in vs))
                   for b,vs in bins.items()], key=lambda p:(-p[1],p[0]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=12.)
    parser.add_argument('--distance',type=float,default=.40,help='Near-return radius from base origin, in metres')
    parser.add_argument('--base',default='base_footprint')
    parser.add_argument('--topic',default='/scan')
    parser.add_argument('--output',default='lidar_near.csv')
    args = parser.parse_args()
    if not 1 <= args.seconds <= 120 or not .1 <= args.distance <= 2:
        parser.error('seconds must be 1..120 and distance 0.1..2 m')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener, TransformException
    rclpy.init()
    node = rclpy.create_node('ballmate_lidar_diagnostic')
    buf = Buffer()
    listener = TransformListener(buf,node)
    pending = deque(maxlen=40)
    sub = node.create_subscription(LaserScan,args.topic,lambda m: pending.append((time.monotonic(),m)),qos_profile_sensor_data)
    rows=[]; scans=0; dropped=0; last=None; error=''; frame=''; ranges=None
    deadline=time.monotonic()+args.seconds
    try:
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            while pending:
                received,scan=pending[0]
                stamp=(scan.header.stamp.sec,scan.header.stamp.nanosec)
                if stamp==(0,0) or (last is not None and stamp<=last):
                    pending.popleft(); dropped+=1; continue
                try:
                    tr=buf.lookup_transform(args.base,scan.header.frame_id,Time.from_msg(scan.header.stamp)).transform
                except TransformException as exc:
                    error=str(exc)
                    if time.monotonic()-received<.7: break
                    pending.popleft(); dropped+=1; continue
                pending.popleft(); last=stamp; scans+=1
                frame=scan.header.frame_id; ranges=(scan.range_min,scan.range_max)
                rows.extend((scans,*p) for p in near_points(scan,tr,args.distance))
    finally:
        node.destroy_node(); rclpy.shutdown()
    with open(args.output,'w',newline='') as f:
        w=csv.writer(f);w.writerow(['scan','laser_angle_deg','laser_range_m','base_x_m','base_y_m','base_bearing_deg']);w.writerows(rows)
    print(f'Valid transformed scans: {scans}; dropped: {dropped}; near rays: {len(rows)}')
    print(f'Laser frame: {frame}; base frame: {args.base}; declared range: {ranges}')
    if not scans:
        print('No usable scans. Check ROS_DOMAIN_ID, bringup and TF. Last TF error:',error)
        return 1
    print('Base bearing + = left, - = right; x + = forward, y + = left.')
    print('bearing | scans | median laser range | median x | median y')
    for b,n,r,x,y in summarize(rows):
        print(f'{b:+4d} deg | {n:3d}/{scans} | {r*100:6.1f} cm | {x*100:+6.1f} cm | {y*100:+6.1f} cm')
    print('CSV:',args.output)
    return 0


if __name__=='__main__':
    raise SystemExit(main())
