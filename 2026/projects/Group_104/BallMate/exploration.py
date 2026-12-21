"""Local, odometry-based mapping and short forward-arc exploration."""
import math
import os
import json
import subprocess
import sys
import time
import uuid
from collections import deque


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


def distance(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def arc(p, length, curvature):
    x, y, theta = p
    angle = theta + length*curvature
    if abs(curvature) < 1e-9:
        return x+length*math.cos(theta), y+length*math.sin(theta), theta
    return (x+(math.sin(angle)-math.sin(theta))/curvature,
            y+(math.cos(theta)-math.cos(angle))/curvature, wrap(angle))


def arc_speed(cfg, curvature):
    """Reduce linear speed on tight arcs to preserve the planned curvature."""
    if abs(curvature) < 1e-9:
        return cfg['speed']
    return min(cfg['speed'], cfg['turn_speed']/abs(curvature))


def validated_settings(cfg, supplied):
    out = dict(cfg)
    limits = cfg['limits']
    if set(supplied) != set(limits):
        raise ValueError('All exploration settings must be supplied.')
    for key, (low, high) in limits.items():
        val = supplied[key]
        if isinstance(val, bool) or not isinstance(val, (float, int)) or not math.isfinite(val) or not low <= val <= high:
            raise ValueError(f'{key}: expected {low} to {high}.')
        out[key] = float(val)
    # The user is a fixed point behind the starting robot, not a tracked person.
    minimum = out['rear_extent'] + out['initial_body_gap']
    if out['user_distance'] < minimum:
        raise ValueError(f'Initial rear clearance requires at least {minimum:.2f} m from the robot center. Check actual rear extent and distance.')
    if out['user_distance'] > out['radius'] - out['boundary_margin']:
        raise ValueError('Starting robot must be inside the exploration radius.')
    if out['travel'] < out['min_explore']:
        raise ValueError('Exploration travel is too short.')
    return out


def ray_cells(a, b):
    """Bresenham cells, including both ends."""
    x, y = a
    tx, ty = b
    dx, dy = abs(tx-x), -abs(ty-y)
    sx, sy = (1 if x < tx else -1), (1 if y < ty else -1)
    err = dx+dy
    while True:
        yield x, y
        if (x,y) == (tx,ty):
            return
        e = 2*err
        if e >= dy:
            err += dy
            x += sx
        if e <= dx:
            err += dx
            y += sy


class LocalGrid:
    def __init__(self, cfg, user):
        self.cfg, self.user = cfg, user
        self.has_user = True  # Map origin is a person unless explicitly a floor test.
        self.res = cfg['resolution']
        self.cells = {}  # 1 occupied, 0 observed free, missing unknown.
        self.cache = {}
        self.boundary_cells = {}  # Cached virtual wall, separate from measured occupancy.
        self.free_votes = {}  # Cell -> scan indices of recent free observations.
        self.scan_index = 0
        self.latest_hits = set()
        self.coverage = []
        self.body_radius = math.hypot(max(cfg['front_extent'],cfg['rear_extent']),cfg['half_width'])
        self.required = self.body_radius+cfg['clearance']
        self.person_required = max(cfg['clearance']+cfg['person_clearance'],
                                   cfg.get('person_min_combined_clearance',0.))
        # Account for a cell's diagonal and a center anywhere in its cell.
        self.quantization = math.sqrt(2)*self.res
        reach = math.ceil((max(cfg['score_range'], self.required)+self.quantization)/self.res)
        self.offsets = sorted((math.hypot(i,j)*self.res, i,j)
                              for i in range(-reach,reach+1) for j in range(-reach,reach+1))

    def cell(self, p):
        return math.floor((p[0]-self.user[0])/self.res+1e-9), math.floor((p[1]-self.user[1])/self.res+1e-9)

    def outside_cell(self, cell):
        # A grid square intersecting the outside is conservatively occupied.
        # The wall follows the active radius, not the laser range.
        radius = self.cfg['radius']
        key = (radius, cell)
        if key not in self.boundary_cells:
            i,j = cell
            x = max(abs(i),abs(i+1))*self.res
            y = max(abs(j),abs(j+1))*self.res
            self.boundary_cells[key] = x*x+y*y > radius*radius+1e-12
        return self.boundary_cells[key]

    def cell_state(self, cell):
        # Keep raw observations so changing/rebasing a map does not create fake hits.
        return 1 if self.outside_cell(cell) else self.cells.get(cell)

    def departure_cells(self, p, length=0.):
        # Exact cell-square intersection: do not inflate an already complete
        # rectangular collision test a second time for grid/angle rounding.
        # Touching the physical body blocks; touching only the *outer edge*
        # of an extra margin does not (the margin itself is still available).
        physical=self.rectangle_cells(p,length,0.,0.,touch=True)
        padded=self.rectangle_cells(p,length,self.cfg['clearance'],
                                    min(self.cfg['clearance'],self.cfg['departure_side_clearance']),touch=False)
        return set(physical)|set(padded)

    def rectangle_cells(self,p,length,front_margin,side_margin,touch,rear_margin=0.):
        x,y,theta=p
        c,d=math.cos(theta),math.sin(theta)
        front=self.cfg['front_extent']+front_margin+length
        rear=self.cfg['rear_extent']+rear_margin
        side=self.cfg['half_width']+side_margin
        half_length=(front+rear)/2
        mid=(front-rear)/2
        mx,my=x+mid*c,y+mid*d
        # SAT: axes of both the oriented rectangle and the axis-aligned cell.
        r=self.res/2
        ex=half_length*abs(c)+side*abs(d)
        ey=half_length*abs(d)+side*abs(c)
        lo=self.cell((mx-ex-r,my-ey-r)); hi=self.cell((mx+ex+r,my+ey+r))
        cell_projection=r*(abs(c)+abs(d))
        eps=1e-9 if touch else -1e-9
        for i in range(lo[0],hi[0]+1):
            for j in range(lo[1],hi[1]+1):
                dx=self.user[0]+(i+.5)*self.res-mx
                dy=self.user[1]+(j+.5)*self.res-my
                if (abs(dx)<=ex+r+eps and abs(dy)<=ey+r+eps
                        and abs(dx*c+dy*d)<=half_length+cell_projection+eps
                        and abs(-dx*d+dy*c)<=side+cell_projection+eps):
                    yield i,j

    def footprint_cells(self, p, physical=False, departure=False, sweep=0.):
        if departure and not physical:
            return self.departure_cells(p)
        # Exact oriented cell intersection for all headings, not only departure.
        # Front braking margin is separate from lateral/rear clearance.
        side=0. if physical else min(self.cfg['clearance'],self.cfg['arc_side_clearance'])
        front=0. if physical else self.cfg['clearance']
        return self.rectangle_cells(p,0.,front+sweep,side+sweep,True,rear_margin=side+sweep)

    def seed_start(self, p):
        # Only the manually confirmed starting envelope, not the whole map.
        # Never overwrite an observed obstacle.
        for cell in self.footprint_cells(p, physical=True):
            self.cells.setdefault(cell,0)
        self.cache.clear()

    def person_gap(self,p):
        # Euclidean distance from the saved point to the oriented physical box.
        dx=self.user[0]-p[0];dy=self.user[1]-p[1]
        c,d=math.cos(p[2]),math.sin(p[2])
        u=dx*c+dy*d;v=-dx*d+dy*c
        return math.hypot(max(0.,u-self.cfg['front_extent'],-self.cfg['rear_extent']-u),
                          max(0.,abs(v)-self.cfg['half_width']))

    def inside(self,p):
        return distance(p,self.user)<=self.cfg['radius']-self.cfg['boundary_margin']

    def obstacle_safe(self,p):
        # Unknown cells are not traversable. Fast path for a fully clear circle.
        return all(self.cell_state(cell)==0 and cell not in self.latest_hits
                   for cell in self.footprint_cells(p))

    def departure_safe(self,p,start):
        return self.departure_pose_allowed(p,start) and not self.departure_blocked(p,start)

    def departure_pose_allowed(self,p,start):
        # Only straight motion away from the saved user is eligible.
        dx=p[0]-start[0];dy=p[1]-start[1]
        c,d=math.cos(start[2]),math.sin(start[2])
        if not (dx*c+dy*d>=-1e-6
                and abs(-dx*d+dy*c)<=self.cfg['path_tolerance']
                # Use the existing arc tracking tolerance, not the much tighter
                # final docking heading tolerance. The measured heading is used
                # for the entire straight swept rectangle below.
                and abs(wrap(p[2]-start[2]))<=0.25
                and ((p[0]-self.user[0])*math.cos(p[2])
                     +(p[1]-self.user[1])*math.sin(p[2]))>=self.cfg['rear_extent']
                and self.person_gap(p)+1e-6>=self.person_gap(start)
                and self.person_gap(p)>=self.cfg['initial_body_gap']
                and self.inside(p)):
            return False
        return True

    def departure_blocked(self,p,start,length=0.):
        # During strictly forward departure the rear safety extension is not
        # swept into new space. Check the exact physical rear, full front
        # clearance and configured side clearance against the whole cell square.
        # Never erase any observed obstacle or treat unknown cells as free.
        return {cell for cell in self.departure_cells(p,length)
                if self.cell_state(cell)!=0 or cell in self.latest_hits}

    def arc_blocked(self,p,length,k,departure=None):
        if departure is not None:
            return self.departure_blocked(p,departure,length)
        blocked=set()
        for q,pad in self.arc_samples(p,length,k):
            blocked.update(c for c in self.footprint_cells(q,sweep=pad)
                           if self.cell_state(c)!=0 or c in self.latest_hits)
        return blocked

    def arc_samples(self,p,length,k):
        # Bound movement of a footprint corner between adjacent samples.
        n=max(1,math.ceil(length/(self.res/2)))
        extent=math.hypot(max(self.cfg['front_extent'],self.cfg['rear_extent'])+self.cfg['clearance'],self.cfg['half_width']+self.cfg['clearance'])
        pad=length/(2*n)*(1+abs(k)*extent)
        for i in range(n+1):
            yield arc(p,length*i/n,k),pad

    def rotation_blocked(self,p):
        return self.turn_blocked(p)

    def turn_blocked(self,p,margin=0.):
        # Check the continuous swept disc against actual cell squares, not
        # a center-distance approximation with another full cell of inflation.
        x,y=p[:2]; r=self.required+margin
        a,b=self.cell((x-r,y-r)); c,d=self.cell((x+r,y+r))
        blocked=set()
        for i in range(a-1,c+1):
            for j in range(b-1,d+1):
                dx=max(0.,self.user[0]+i*self.res-x,x-self.user[0]-(i+1)*self.res)
                dy=max(0.,self.user[1]+j*self.res-y,y-self.user[1]-(j+1)*self.res)
                if dx*dx+dy*dy<=r*r+1e-12 and (self.cell_state((i,j))!=0 or (i,j) in self.latest_hits):
                    blocked.add((i,j))
        return blocked

    def rotation_safe(self,p,margin=0.):
        # A full swept circle is conservative for the final in-place left turn.
        return (self.inside(p) and not self.turn_blocked(p,margin)
                and (not self.has_user or distance(p,self.user)>=self.body_radius+self.person_required+margin))

    def integrate(self, laser, msg):
        if not all(math.isfinite(v) for v in (msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max)) or msg.angle_increment == 0 or msg.range_max <= 0:
            return False
        n=len(msg.ranges)
        if n<self.cfg['min_scan_rays'] or n>self.cfg['max_scan_rays'] or msg.range_min<0 or msg.range_max<=msg.range_min:
            return False
        angles=[laser[2]+msg.angle_min+i*msg.angle_increment for i in range(n)]
        good=[math.isfinite(r) and r>0 and msg.range_min<=r<=msg.range_max for r in msg.ranges]
        if sum(good)<max(self.cfg['min_scan_rays'],n*self.cfg['min_scan_fraction']):
            return False
        # A full sweep must have useful returns in several angular sectors.
        sectors={int((a%(2*math.pi))/(math.pi/4)) for a,v in zip(angles,good) if v}
        if len(sectors)<self.cfg['min_scan_sectors']:
            return False
        origin = self.cell(laser)
        free, occupied = set(), set()
        valid = 0
        for i,r in enumerate(msg.ranges):
            # Invalid/no-return values are NOT assumed free on an unverified driver.
            if not math.isfinite(r) or r <= 0 or not msg.range_min <= r <= msg.range_max:
                continue
            valid += 1
            angle = laser[2]+msg.angle_min+i*msg.angle_increment
            cap = min(r, self.cfg['map_range'])
            end = self.cell((laser[0]+cap*math.cos(angle), laser[1]+cap*math.sin(angle)))
            cells = list(ray_cells(origin,end))
            # A return beyond the local map's range clears the ray, not its endpoint as an obstacle.
            if r <= self.cfg['map_range']:
                free.update(cells[:-1]); occupied.add(end)
            else:
                free.update(cells)
        if not valid:
            return False
        # A single return blocks immediately. Only actual free rays can clear it.
        # Sparse beams can miss a cell on intervening scans; keep bounded evidence
        # instead of resetting all votes whenever a cell was not observed.
        self.scan_index += 1
        window = max(self.cfg['clear_confirmations'], self.cfg.get('clear_window_scans', 8))
        oldest = self.scan_index-window+1
        self.latest_hits=occupied
        self.coverage=list(zip(angles,good))
        for p, votes in list(self.free_votes.items()):
            recent = [v for v in votes if v >= oldest]
            if recent and p not in occupied and self.cells.get(p)==1:
                self.free_votes[p]=recent
            else:
                self.free_votes.pop(p,None)
        for p in free-occupied:
            if self.cells.get(p)==1:
                votes=self.free_votes.setdefault(p,[])
                votes.append(self.scan_index)
                if len(votes)<self.cfg['clear_confirmations']:
                    continue
            self.cells[p]=0
            self.free_votes.pop(p,None)
        for p in occupied:
            self.cells[p]=1
            self.free_votes.pop(p,None)
        self.cache.clear()
        return True

    def observed_direction(self,theta,rotating=False):
        if not self.coverage:
            return False
        centers=[theta+i*math.pi/4 for i in range(8)] if rotating else [theta-math.pi/4,theta,theta+math.pi/4]
        for center in centers:
            values=[good for a,good in self.coverage if abs(wrap(a-center))<=math.pi/8]
            if not values or sum(values)<max(1,len(values)*self.cfg['min_sector_fraction']):
                return False
        return True

    def clearance(self,p):
        key=(self.cfg['radius'],self.cell(p))
        if key not in self.cache:
            a,b=key[1]
            nearest=self.offsets[-1][0]
            for d,i,j in self.offsets:
                if self.cell_state((a+i,b+j)) != 0:
                    nearest=d
                    break
            self.cache[key]=max(0.0, min(nearest-self.quantization, max(self.cfg['score_range'],self.required)+self.res))
        return self.cache[key]

    def safe(self,p):
        return (self.inside(p) and (not self.has_user or self.person_gap(p)>=self.person_required)
                and self.obstacle_safe(p))

    def arc_safe(self,p,length,k):
        for q,pad in self.arc_samples(p,length,k):
            if (distance(q,self.user)+pad>self.cfg['radius']-self.cfg['boundary_margin']+1e-9
                    or (self.has_user and self.person_gap(q)<self.person_required+pad)
                    or any(self.cell_state(c)!=0 or c in self.latest_hits for c in self.footprint_cells(q,sweep=pad))):
                return False
        return True


def reachable(grid, start, depth=None, first_length=None, goal=None, deadline=None):
    """Bounded beam search; no reversing or in-place turns during exploration."""
    cfg=grid.cfg
    depth=cfg['search_depth'] if depth is None else depth
    frontier=[(start, [], 0.0)]
    results=[]
    for level in range(depth):
        candidates={}
        length=cfg['segment'] if level or first_length is None else first_length
        if length <= 0:
            break
        for p,path,cost in frontier:
            for k in cfg['curvatures']:
                if deadline is not None and time.perf_counter()>=deadline:
                    return results
                if arc_speed(cfg,k)<0.035:
                    continue
                # A candidate must admit the minimum-speed lookahead, too.
                # Otherwise a short segment near the radius/wall is selected
                # and immediately rejected by the controller forever.
                min_look=0.035*cfg['lookahead_time']+cfg['pose_tolerance']
                if not grid.arc_safe(p,max(length,min_look),k):
                    continue
                q=arc(p,length,k)
                # Straight preferred, then left over right for equal alternatives.
                turn_cost=cost+abs(k)*length*0.015+(0.008 if k<0 else 0)
                new=(q,path+[(length,k)],turn_cost)
                key=(*grid.cell(q),round(wrap(q[2])/0.30))
                prev=candidates.get(key)
                if prev is None or turn_cost<prev[2]:
                    candidates[key]=new
        if not candidates:
            break
        def rank(item):
            p,path,cost=item
            if goal is not None:
                return -distance(p,goal)-cost+0.05*grid.clearance(p)
            return grid.clearance(p)+0.10*distance(p,start)-cost
        frontier=sorted(candidates.values(),key=rank,reverse=True)[:cfg['beam_width']]
        results.extend(frontier)
    return results


def choose_space(grid, start, deadline=None):
    # Score by distance to both occupied and unknown space; only reachable poses.
    margin=grid.cfg['pose_tolerance']*1.5
    options=[(start,[],0.0)] if grid.safe(start) and grid.rotation_safe(start,margin) else []
    options.extend(item for item in reachable(grid,start,deadline=deadline) if grid.rotation_safe(item[0],margin))
    # The full mission can reserve space for the later loaded turn after docking.
    minimum=grid.cfg.get('placement_min_user_distance',0.)
    if minimum:
        options=[item for item in options if distance(item[0],grid.user)>=minimum]
    if not options:
        return None
    return max(options,key=lambda item:(round(grid.clearance(item[0]),3),-item[2]-0.02*sum(s[0] for s in item[1])))


class Exploration:
    """ROS adapter. Runs in the existing robot monitor, not on the laptop."""
    ACTIVE={'Preparing','Exploring','Finding space','Driving to space','Facing user'}
    def __init__(self,node,cfg,guard_source):
        self.node=node
        self.base=cfg
        self.cfg=cfg
        self.guard_source=guard_source
        self.phase='Idle'; self.detail='Ready when sensors and motion settings are available.'
        self.odom=None; self.scan=None; self.odom_received=0.; self.scan_received=0.
        self.guard=None; self.grid=None; self.user=None; self.goal=None
        self.map_stamp=None; self.map_received=0.; self.last_control=0.
        self.command_id=None; self.tf=None; self.sensor_frames={}; self.sensor_stamps={}; self.listener=None; self.setup_error=None
        self.emergency_pub=None; self.emergency_until=0.; self.emergency_started=False
        self.last_map_snapshot=None; self.map_version=0; self.cancel_ack=None
        self.lock_fd=None; self.bad_scan=False; self.blocked_cells=set()
        self.scan_buffer=deque(maxlen=cfg['scan_buffer_size'])
        self.map_error='Waiting for a transformed scan'
        self.guard_name=None; self.graph_clear_since=None
        self.sensor_graph_ready=True
        self.waiting_since=None; self.before_wait_detail=None
        self.clearance_wait_since=None; self.clearance_clear_count=0; self.clearance_last_scan=None
        try:
            from tf2_ros import Buffer, TransformListener
            self.tf=Buffer()
            self.listener=TransformListener(self.tf,node)
        except Exception as exc:
            self.setup_error=f'TF unavailable: {exc}'

    @staticmethod
    def stamp_key(msg):
        return (msg.header.stamp.sec,msg.header.stamp.nanosec)

    def receive(self,key,msg):
        stamp=self.stamp_key(msg)
        frame=(msg.header.frame_id,getattr(msg,'child_frame_id',''))
        previous=self.sensor_stamps.get(key)
        old_frame=self.sensor_frames.get(key)
        if old_frame is not None and frame!=old_frame:
            self.abort('Sensor coordinate frame changed; start a new map.')
            self.scan_buffer.clear()
            previous=None
        if previous is not None and stamp<=previous:
            # Repeated/out-of-order samples must not refresh motion or map age.
            # A genuine backwards clock jump requires a new session/map.
            if previous[0]-stamp[0]>1:
                self.abort('Sensor timestamp moved backwards; start a new map.')
                self.sensor_stamps.pop(key,None)
                self.scan_buffer.clear()
                setattr(self,key,None)
                setattr(self,key+'_received',0.)
            return
        self.sensor_stamps[key]=stamp;self.sensor_frames[key]=frame
        received=time.monotonic()
        setattr(self,key,msg);setattr(self,key+'_received',received)
        if key=='scan': self.scan_buffer.append((msg,received))

    def pose(self):
        p=self.odom.pose.pose
        out=(p.position.x,p.position.y,yaw(p.orientation))
        if not all(math.isfinite(v) for v in out):
            raise ValueError('Invalid odometry pose.')
        return out

    def fresh(self,now):
        if not self.sensor_graph_ready or self.odom is None or self.scan is None:
            return False
        if now-self.odom_received>self.cfg['odom_timeout'] or now-self.scan_received>self.cfg['scan_timeout']:
            return False
        for msg in (self.odom,self.scan):
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            age=self.node.get_clock().now().nanoseconds/1e9-stamp
            if not stamp or not -0.10 <= age <= self.cfg['header_timeout']:
                return False
        return True

    def update_map(self):
        if self.scan is None or self.grid is None or not self.scan_buffer:
            return False
        # The newest scan may precede its TF by one or more odometry updates.
        # Try the newest transformable *fresh* scan, not a latest-time TF.
        # No blocking wait in the executor, no unbounded queue.
        now=time.monotonic()
        ros_now=self.node.get_clock().now().nanoseconds/1e9
        for msg,received in reversed(self.scan_buffer):
            key=self.stamp_key(msg)
            if self.map_stamp is not None and key<=self.map_stamp:
                break
            if received<=self.started or self.odom_received<=self.started:
                continue
            age=ros_now-(key[0]+key[1]/1e9)
            if now-received>self.cfg['scan_timeout'] or not -.10<=age<=self.cfg['header_timeout']:
                continue
            try:
                from rclpy.time import Time
                t=self.tf.lookup_transform(self.odom.header.frame_id,msg.header.frame_id,Time.from_msg(msg.header.stamp)).transform
                laser=(t.translation.x,t.translation.y,yaw(t.rotation))
                if not all(math.isfinite(v) for v in laser):
                    self.map_error='Non-finite LiDAR transform'; continue
            except Exception as exc:
                self.map_error=f'{type(exc).__name__}: {exc}'[:300]
                continue
            if not self.grid.integrate(laser,msg):
                self.bad_scan=True
                self.map_error='Insufficient valid LiDAR scan coverage'
                return False
            self.bad_scan=False
            self.map_stamp=key; self.map_received=received
            self.map_error=''
            return True
        return False

    def velocity_publishers(self):
        # One graph snapshot rather than separate count/name queries.
        return self.node.get_publishers_info_by_topic(self.cfg['cmd_topic'])

    @staticmethod
    def publisher_names(infos):
        return ', '.join(f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in infos) or 'none'

    def own_velocity_publisher(self,infos):
        return (len(infos)==1 and infos[0].node_name==self.guard_name
                and infos[0].node_namespace=='/'
                and infos[0].topic_type=='geometry_msgs/msg/TwistStamped')

    def map_snapshot(self):
        # Bounded, compact grid, one ASCII character per cell; no extra ROS node.
        if self.grid is None:
            return self.last_map_snapshot
        g=self.grid
        # View the working area plus enough space for the robot and clearance.
        n=math.ceil((g.cfg['radius']+g.required+.15)/g.res)+2
        p=getattr(self,'last_pose',None)
        blocked=getattr(self,'blocked_cells',set())
        rows=[''.join('X' if (x,y) in blocked and g.cell_state((x,y))==1 else
                      '!' if (x,y) in blocked else '#' if g.outside_cell((x,y)) else
                      'H' if (x,y) in g.latest_hits else 'M' if g.cell_state((x,y))==1 else
                      '.' if g.cell_state((x,y))==0 else '?' for x in range(-n,n+1))
              for y in range(n,-n-1,-1)]
        self.map_version+=1
        return dict(id=self.command_id,version=self.map_version,rows=rows,origin=[-n,n],resolution=g.res,
                    user=list(g.user),pose=list(p) if p is not None else None,goal=self.goal,
                    radius=g.cfg['radius'],front=g.cfg['front_extent'],rear=g.cfg['rear_extent'],width=g.cfg['half_width'],
                    phase=self.phase,detail=self.detail)

    def status(self):
        ready=(self.phase not in self.ACTIVE and not self.setup_error and self.fresh(time.monotonic())
               and (self.guard is None or self.guard.poll() is not None and (self.guard.poll()==0 or not self.emergency_started)))
        detail=self.setup_error if self.phase=='Idle' and self.setup_error else self.detail
        return dict(phase=self.phase,detail=detail,ready=bool(ready and self.emergency_pub is None),id=self.command_id,
                    travel=round(getattr(self,'travelled',0.),2), cancel_ack=self.cancel_ack,
                    stopping=bool(self.emergency_pub is not None or self.guard is not None and self.guard.poll() is None and self.phase not in self.ACTIVE))

    def start(self,settings,command_id,last_ping):
        if self.phase in self.ACTIVE or self.emergency_pub is not None or self.guard is not None and (self.guard.poll() is None or self.guard.poll()!=0 and self.emergency_started):
            raise ValueError('A motion session is still active or stopping.')
        self.command_id=command_id
        self.cancel_ack=None
        self.cfg=validated_settings(self.base,settings)
        now=time.monotonic()
        if self.setup_error:
            raise ValueError(self.setup_error)
        if now-last_ping>self.cfg['link_timeout'] or not self.fresh(now):
            raise ValueError('Fresh LiDAR, odometry and SSH heartbeat are required.')
        topic=self.cfg['cmd_topic']
        subscribers=self.node.get_subscriptions_info_by_topic(topic)
        if not any(s.topic_type=='geometry_msgs/msg/TwistStamped' for s in subscribers):
            raise ValueError('No TwistStamped velocity subscriber. Check TurtleBot3 bringup.')
        p=self.pose(); d=self.cfg['user_distance']
        self.user=(p[0]-d*math.cos(p[2]),p[1]-d*math.sin(p[2]))
        self.last_map_snapshot=None; self.bad_scan=False; self.blocked_cells=set()
        self.grid=LocalGrid(self.cfg,self.user)
        self.grid.seed_start(p)
        self.goal=None; self.map_stamp=self.stamp_key(self.scan); self.map_received=0.
        self.departing=not self.grid.safe(p)
        # The safe straight-departure condition is evaluated after a new scan.
        self.segment_state=None; self.route=[]; self.travelled=0.; self.replans=0
        self.started=now; self.last_control=0.; self.start_pose=p; self.last_pose=p
        self.guard=None; self.emergency_started=False
        self.guard_name='ballmate_velocity_guard_'+uuid.uuid4().hex
        self.graph_clear_since=None; self.waiting_since=None; self.before_wait_detail=None
        self.clearance_wait_since=None; self.clearance_clear_count=0; self.clearance_last_scan=None
        self.scan_buffer.clear(); self.map_error='Waiting for a transformed scan'
        self.phase='Preparing'; self.detail='Checking local map and velocity interface.'

    def spawn_guard(self):
        self.guard=subprocess.Popen([sys.executable,'-u','-c',self.guard_source,json.dumps({**self.cfg,'guard_name':self.guard_name})],
                                    stdin=subprocess.PIPE,stdout=sys.stderr,stderr=sys.stderr,start_new_session=True,
                                    pass_fds=() if self.lock_fd is None else (self.lock_fd,))
        os.set_blocking(self.guard.stdin.fileno(),False)

    def send(self,v,w):
        if self.guard is None or self.guard.poll() is not None:
            raise RuntimeError('Local velocity guard is not running.')
        raw=(json.dumps([time.monotonic(),v,w])+'\n').encode()
        if os.write(self.guard.stdin.fileno(),raw)!=len(raw):
            raise RuntimeError('Velocity pipe was not written completely.')
        if v or w:
            self.emergency_started=True

    def emergency_zero(self):
        # Only zero commands, and only if the independent guard died unexpectedly.
        from geometry_msgs.msg import TwistStamped
        if self.emergency_pub is None:
            self.emergency_pub=self.node.create_publisher(TwistStamped,self.cfg['cmd_topic'],1)
            self.emergency_until=time.monotonic()+self.cfg['stop_burst']
        msg=TwistStamped(); msg.header.stamp=self.node.get_clock().now().to_msg()
        self.emergency_pub.publish(msg)

    def finish(self,phase,detail):
        # EOF makes the independent guard publish zero repeatedly before exiting.
        if self.guard is not None and self.guard.poll() is not None and self.emergency_started:
            try: self.emergency_zero()
            except Exception: pass
            self.emergency_started=False
        if self.guard is not None and self.guard.stdin is not None and not self.guard.stdin.closed:
            try:
                self.send(0.,0.)
            except Exception:
                pass
            try:
                self.guard.stdin.close()
            except OSError:
                pass
        self.phase=phase; self.detail=detail; self.segment_state=None
        self.waiting_since=None; self.clearance_wait_since=None; self.scan_buffer.clear()
        self.route=[]
        if phase!='Complete':
            if self.grid is not None:
                self.last_map_snapshot=self.map_snapshot()
            self.grid=None; self.user=None; self.goal=None
            self.map_stamp=None; self.map_received=0.

    def abort(self,detail):
        if self.phase in self.ACTIVE:
            self.finish('Stopped',detail)

    def shutdown(self):
        self.abort('Robot connection closed.')
        if self.guard is not None and self.guard.poll() is None:
            try:
                self.guard.wait(timeout=self.cfg['stop_burst']+2.)
            except subprocess.TimeoutExpired:
                # SIGTERM gives the guard another opportunity to publish zero.
                self.guard.terminate()
                try: self.guard.wait(timeout=self.cfg['stop_burst']+2.)
                except subprocess.TimeoutExpired:
                    self.guard.kill()
                    self.guard.wait(timeout=2.)
        if self.guard is not None and self.guard.poll() not in (None,0) and self.emergency_started:
            self.emergency_started=False
            self.emergency_zero()
        if self.emergency_pub is not None:
            while time.monotonic()<self.emergency_until:
                self.emergency_zero(); time.sleep(self.cfg['control_interval'])
            self.node.destroy_publisher(self.emergency_pub); self.emergency_pub=None

    def begin_segment(self,p,length,k,now):
        self.segment_state=dict(start=p,length=length,k=k,progress=0.,last=p,progress_at=now)

    def live_coverage(self,p,rotating=False):
        return self.grid.observed_direction(p[2],rotating)

    def do_segment(self,p,now):
        s=self.segment_state
        step=distance(p,s['last'])
        if step>self.cfg['path_tolerance']:
            raise RuntimeError('Odometry jumped during motion.')
        last=s['last']
        forward=(p[0]-last[0])*math.cos(last[2])+(p[1]-last[1])*math.sin(last[2])
        s['progress']=max(0.,s['progress']+forward); s['last']=p
        if s['progress']-s.get('progress_checkpoint',0.)>=0.005:
            s['progress_at']=now; s['progress_checkpoint']=s['progress']
        if now-s['progress_at']>self.cfg['progress_timeout']:
            raise RuntimeError('No measured movement; stopped.')
        expected=arc(s['start'],s['progress'],s['k'])
        if distance(p,expected)>self.cfg['path_tolerance'] or abs(wrap(p[2]-expected[2]))>0.25:
            raise RuntimeError('Robot deviated from the planned arc.')
        remaining=s['length']-s['progress']
        if remaining <= self.cfg['pose_tolerance']/2:
            if self.phase=='Exploring': self.travelled+=s['progress']
            self.segment_state=None
            self.send(0.,0.)
            return True
        v=min(arc_speed(self.cfg,s['k']),max(0.035,remaining*2.5))
        if not self.live_coverage(p):
            raise RuntimeError('Current LiDAR coverage is insufficient in the forward direction.')
        # Follow measured heading, not elapsed wall-clock motion.
        w=0. if getattr(self,'departing',False) else s['k']*v+0.8*wrap(expected[2]-p[2])
        w=max(-self.cfg['turn_speed'],min(self.cfg['turn_speed'],w))
        # Try lower speeds before abandoning a segment near a wall. Keep the
        # same commanded curvature and a complete stopping-distance check.
        curvature=w/v
        def corridor(speed):
            look=speed*self.cfg['lookahead_time']+self.cfg['pose_tolerance']
            return (self.departure_arc_safe(p,look) if getattr(self,'departing',False)
                    else self.grid.arc_safe(p,look,curvature))
        requested=v
        clear=corridor(v)
        while v>0.035 and not clear:
            v=max(0.035,v/2)
            clear=corridor(v)
        if not clear:
            look=requested*self.cfg['lookahead_time']+self.cfg['pose_tolerance']
            self.blocked_cells=self.grid.arc_blocked(p,look,curvature,self.start_pose if getattr(self,'departing',False) else None)
            self.send(0.,0.)
            if self.phase=='Exploring': self.travelled+=s['progress']
            self.segment_state=None
            return False
        w=curvature*v
        self.blocked_cells=set()
        self.send(v,w)
        return None

    def departure_arc_safe(self,p,length):
        # A straight translation sweeps one continuous rectangle, not a
        # sequence of rounded masks with gaps between sampled positions.
        end=arc(p,length,0.)
        return (self.grid.departure_pose_allowed(p,self.start_pose)
                and self.grid.departure_pose_allowed(end,self.start_pose)
                and not self.grid.departure_blocked(p,self.start_pose,length))

    def tick(self,last_ping):
        if self.emergency_pub is not None:
            if time.monotonic()<self.emergency_until:
                self.emergency_zero()
            else:
                self.node.destroy_publisher(self.emergency_pub); self.emergency_pub=None
        if self.phase not in self.ACTIVE:
            if self.guard is not None and self.guard.poll() not in (None,0) and self.emergency_started:
                self.emergency_started=False
                self.emergency_zero()
            return
        now=time.monotonic()
        if now-self.last_control<self.cfg['control_interval']:
            return
        self.last_control=now
        try:
            self._tick(now,last_ping)
        except Exception as exc:
            self.finish('Stopped',str(exc))

    def wait_for_sensors(self,now,reason):
        if getattr(self,'clearance_wait_since',None) is not None:
            self.clearance_clear_count=0
            self.clearance_last_scan=self.map_received
        if self.waiting_since is None:
            self.waiting_since=now
            self.before_wait_detail=self.detail
        self.send(0.,0.)
        elapsed=now-self.waiting_since
        self.detail=f'Waiting for sensor data ({elapsed:.1f} s): {reason}'
        if elapsed>=self.cfg['sensor_recovery_timeout']:
            raise RuntimeError(f'Sensor recovery timed out: {reason}')

    def clearance_ready(self,now,reason):
        """Stop immediately, but preserve the mission until clearance is verified."""
        since=getattr(self,'clearance_wait_since',None)
        if reason is None and since is None:
            return True
        if since is None:
            self.clearance_wait_since=since=now
        self.send(0.,0.)
        if self.segment_state is not None:
            self.segment_state['progress_at']=now
        if self.phase=='Facing user':
            self.face_progress_at=now
        if reason is not None:
            self.clearance_reason=reason
            self.clearance_clear_count=0
            self.clearance_last_scan=self.map_received
        elif self.map_received!=self.clearance_last_scan:
            self.clearance_last_scan=self.map_received
            self.clearance_clear_count+=1
        elapsed=now-since
        if elapsed>=self.cfg['sensor_recovery_timeout']:
            raise RuntimeError(f'Clearance recovery timed out: {self.clearance_reason}')
        if reason is not None:
            self.detail=f'Waiting for clearance ({elapsed:.1f} s): {reason}'
            return False
        required=self.cfg['clear_confirmations']
        self.detail=f'Checking clearance: {self.clearance_clear_count}/{required} fresh clear scans.'
        if self.clearance_clear_count<required:
            return False
        self.clearance_wait_since=None
        self.clearance_clear_count=0
        self.blocked_cells=set()
        self.detail='Clearance confirmed; continuing.'
        return True

    def _tick(self,now,last_ping):
        if now-last_ping>self.cfg['link_timeout']:
            raise RuntimeError('SSH heartbeat lost; motion stopped.')
        if now-self.started>self.cfg['mission_timeout']:
            raise RuntimeError('Exploration time limit reached.')
        preparing=self.phase=='Preparing'
        if not preparing:
            if self.guard.poll() is not None:
                raise RuntimeError('Local velocity guard stopped; do not resume automatically.')
            infos=self.velocity_publishers()
            if not self.own_velocity_publisher(infos) or self.node.count_subscribers(self.cfg['cmd_topic'])<1:
                raise RuntimeError('Velocity interface changed; publishers: '+self.publisher_names(infos))
        if not self.fresh(now):
            if preparing:
                if now-self.started>=self.cfg['startup_timeout']:
                    raise RuntimeError('Fresh LiDAR or odometry not available at startup.')
                return
            self.wait_for_sensors(now,'LiDAR or odometry is stale'); return
        p=self.pose()
        if (distance(p,self.last_pose)>self.cfg['path_tolerance']
                or abs(wrap(p[2]-self.last_pose[2]))>0.25):
            raise RuntimeError('Unexpected odometry jump.')
        self.last_pose=p
        self.update_map()
        if preparing:
            if now-self.started>self.cfg['startup_timeout']:
                raise RuntimeError('Startup timed out: '+self.detail)
            if getattr(self,'bad_scan',False) or not self.map_received or now-self.map_received>self.cfg['scan_timeout']:
                self.detail='Waiting for map: '+(self.map_error or 'Transformed scan is stale')
                return
            self.departing=not self.grid.safe(p)
            if not self.live_coverage(p):
                self.detail='Waiting for forward LiDAR coverage'; return
            if not (self.grid.departure_safe(p,self.start_pose) if self.departing else self.grid.safe(p)):
                self.blocked_cells=self.grid.departure_blocked(p,self.start_pose) if self.departing else self.grid.arc_blocked(p,0.,0.)
                occupied=sum(self.grid.cell_state(c)==1 or c in self.grid.latest_hits for c in self.blocked_cells)
                unknown=len(self.blocked_cells)-occupied
                # Wait stationary for more scans instead of rejecting the first
                # incomplete map. A real obstacle is still never driven through.
                self.graph_clear_since=None
                self.detail=f'Waiting for clear starting path: {occupied} occupied, {unknown} unknown cells.'
                if self.blocked_cells:
                    x,y=min(((self.grid.user[0]+(i+.5)*self.grid.res,
                              self.grid.user[1]+(j+.5)*self.grid.res) for i,j in self.blocked_cells),
                            key=lambda q:distance(q,p))
                    dx,dy=x-p[0],y-p[1]; c,d=math.cos(p[2]),math.sin(p[2])
                    self.detail+=f' Nearest cell: forward {100*(dx*c+dy*d):.0f} cm, left {100*(-dx*d+dy*c):.0f} cm.'
                return
            self.blocked_cells=set()
            infos=self.velocity_publishers()
            if self.guard is None:
                if infos:
                    self.graph_clear_since=None
                    self.detail='Waiting for previous velocity publishers to disappear: '+self.publisher_names(infos)
                    return
                if self.graph_clear_since is None:
                    self.graph_clear_since=now
                    return
                if now-self.graph_clear_since<self.cfg['publisher_settle_time']:
                    return
                self.spawn_guard(); self.graph_clear_since=None; return
            if self.guard.poll() is not None:
                raise RuntimeError('Local velocity guard failed to start.')
            if not self.own_velocity_publisher(infos) or self.node.count_subscribers(self.cfg['cmd_topic'])<1:
                self.graph_clear_since=None
                self.detail='Waiting for exclusive velocity publisher: '+self.publisher_names(infos)
                return
            if self.graph_clear_since is None:
                self.graph_clear_since=now
                return
            if now-self.graph_clear_since<self.cfg['publisher_settle_time']:
                return
            self.phase='Exploring'; self.detail='Mapping while driving forward on short arcs.'
            self.send(0.,0.); return
        if getattr(self,'bad_scan',False) or not self.map_received or now-self.map_received>self.cfg['scan_timeout']:
            self.wait_for_sensors(now,self.map_error or 'Fresh transformed LiDAR data unavailable'); return
        if not self.live_coverage(p,rotating=self.phase=='Facing user'):
            self.wait_for_sensors(now,'Insufficient LiDAR coverage in direction of motion'); return
        if self.waiting_since is not None:
            if self.map_received<=self.waiting_since:
                self.wait_for_sensors(now,'Waiting for a new transformed scan'); return
            if now-self.waiting_since>=self.cfg['sensor_recovery_timeout']:
                raise RuntimeError('Sensor recovery timed out.')
            # Preserve route and measured progress, but do not count waiting
            # time as a motor stall. Existing path/footprint checks run below.
            if self.segment_state is not None:
                self.segment_state['progress_at']=now
            if self.phase=='Facing user': self.face_progress_at=now
            self.detail=self.before_wait_detail
            self.waiting_since=None
        departing=getattr(self,'departing',False)
        reason=None
        if not (self.grid.departure_safe(p,self.start_pose) if departing else self.grid.safe(p)):
            self.blocked_cells=self.grid.departure_blocked(p,self.start_pose) if departing else self.grid.arc_blocked(p,0.,0.)
            occupied=sum(self.grid.cell_state(c)==1 or c in self.grid.latest_hits for c in self.blocked_cells)
            unknown=len(self.blocked_cells)-occupied
            if self.blocked_cells:
                reason=f'Current clearance blocked: {occupied} occupied, {unknown} unknown cells.'
            elif not self.grid.inside(p):
                reason='Exploration radius boundary reached.'
            elif departing:
                dx,dy=p[0]-self.start_pose[0],p[1]-self.start_pose[1]
                c,d=math.cos(self.start_pose[2]),math.sin(self.start_pose[2])
                reason=(f'Straight departure pose constraint: heading drift '
                        f'{math.degrees(wrap(p[2]-self.start_pose[2])):.1f} deg, lateral drift '
                        f'{100*(-dx*d+dy*c):.1f} cm; user gap {100*self.grid.person_gap(p):.1f} cm.')
            else:
                reason=(f'Saved user separation: {100*self.grid.person_gap(p):.1f} cm; '
                        f'required {100*self.grid.person_required:.1f} cm.')
        elif self.phase=='Facing user' and not self.grid.rotation_safe(p):
            self.blocked_cells=self.grid.rotation_blocked(p)
            reason='Clearance for the final turn is not confirmed.'
        if not self.clearance_ready(now,reason):
            return
        if self.segment_state is not None:
            result=self.do_segment(p,now)
            if result is None:
                return
            if result is False and self.phase=='Driving to space':
                self.route=[]; self.replans+=1
                if self.replans>self.cfg['max_replans']:
                    raise RuntimeError('Route blocked by new obstacles.')
                self.phase='Finding space'
            # During exploration, select another safe arc below.
        if self.phase=='Exploring':
            if getattr(self,'departing',False):
                if self.grid.safe(p) and (self.grid.arc_safe(p,0.035*self.cfg['lookahead_time']+self.cfg['pose_tolerance'],0.) or self.grid.rotation_safe(p)):
                    self.departing=False
                else:
                    # Straight departure may need more than the requested search
                    # travel. It may never exceed the configured outer boundary.
                    length=min(self.cfg['segment'],self.cfg['radius']-self.cfg['boundary_margin']-distance(p,self.user))
                    requested=length
                    min_look=0.035*self.cfg['lookahead_time']+self.cfg['pose_tolerance']
                    while length>self.cfg['pose_tolerance'] and not self.departure_arc_safe(p,max(length,min_look)):
                        length-=self.grid.res/2
                    if length<=self.cfg['pose_tolerance']:
                        self.blocked_cells=self.grid.arc_blocked(p,max(0.,requested),0.,self.start_pose)
                        raise RuntimeError('No clear straight departure from the user.')
                    self.detail='Moving straight away from the saved user position.'
                    self.begin_segment(p,length,0.,now); self.do_segment(p,now); return
            self.detail='Mapping while driving forward on short arcs.'
            remaining=self.cfg['travel']-self.travelled
            if remaining>self.cfg['pose_tolerance']:
                length=min(self.cfg['segment'],remaining)
                deadline=time.perf_counter()+self.cfg['planning_budget']
                options=[]
                while length>self.cfg['pose_tolerance'] and not options and time.perf_counter()<deadline:
                    options=reachable(self.grid,p,depth=1,first_length=length,deadline=deadline)
                    length-=self.grid.res/2
                if options:
                    best=max(options,key=lambda o:(self.grid.clearance(o[0])+0.12*distance(o[0],self.start_pose)-o[2]))
                    self.begin_segment(p,*best[1][0],now); self.send(0.,0.); return
            self.send(0.,0.)
            # If the available exploration travel is shorter than requested,
            # still evaluate the known reachable positions. A safe final pose
            # matters more than an arbitrary minimum travel distance.
            self.phase='Finding space'; self.detail='Selecting the most spacious reachable position.'
        if self.phase=='Finding space':
            self.send(0.,0.)
            result=choose_space(self.grid,p,deadline=time.perf_counter()+self.cfg['planning_budget'])
            if result is None:
                self.blocked_cells=self.grid.rotation_blocked(p)
                occupied=sum(self.grid.cell_state(c)==1 or c in self.grid.latest_hits for c in self.blocked_cells)
                unknown=len(self.blocked_cells)-occupied
                virtual=sum(self.grid.outside_cell(c) for c in self.blocked_cells)
                raise RuntimeError(f'No reachable position with confirmed turning clearance. Current turn: {occupied} occupied ({virtual} virtual wall), {unknown} unknown cells; radius {self.grid.cfg["radius"]:g} m.')
            self.goal,self.route,_=result
            self.phase='Driving to space'; self.detail='Driving to the selected position.'
            return
        if self.phase=='Driving to space':
            if distance(p,self.goal)<=self.cfg['pose_tolerance']*1.5 or not self.route:
                if distance(p,self.goal)>self.cfg['path_tolerance']:
                    self.replans+=1
                    if self.replans>self.cfg['max_replans']:
                        raise RuntimeError('Could not reach selected position accurately.')
                    self.phase='Finding space'; self.send(0.,0.); return
                self.phase='Facing user'; self.detail='Turning counterclockwise toward the saved user position.'
                self.face_progress_at=now; self.face_last=p[2]
                self.send(0.,0.); return
            length,k=self.route.pop(0)
            if not self.grid.arc_safe(p,length,k):
                self.blocked_cells=self.grid.arc_blocked(p,length,k)
                self.route=[]; self.replans+=1
                if self.replans>self.cfg['max_replans']:
                    raise RuntimeError('Route is no longer clear.')
                self.phase='Finding space'; self.send(0.,0.); return
            self.begin_segment(p,length,k,now); self.do_segment(p,now); return
        if self.phase=='Facing user':
            if not self.live_coverage(p,rotating=True):
                raise RuntimeError('Current LiDAR coverage is insufficient for rotation.')
            if not self.grid.rotation_safe(p):
                self.blocked_cells=self.grid.rotation_blocked(p)
                raise RuntimeError('Clearance for the final turn is no longer confirmed.')
            target=math.atan2(self.user[1]-p[1],self.user[0]-p[0])
            error=wrap(target-p[2])
            if abs(error)<=self.cfg['angle_tolerance']:
                self.finish('Complete','Stopped facing the saved user position. Gates unchanged.'); return
            if abs(wrap(p[2]-self.face_last))>0.005:
                self.face_progress_at=now
            self.face_last=p[2]
            if now-self.face_progress_at>self.cfg['progress_timeout']:
                raise RuntimeError('No measured rotation; stopped.')
            counterclockwise=(target-p[2])%(2*math.pi)
            self.blocked_cells=set()
            self.send(0.,min(self.cfg['turn_speed'],max(0.12,counterclockwise*0.9)))
