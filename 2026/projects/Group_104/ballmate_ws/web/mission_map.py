"""Occupancy grid geometry and short known-free route planning."""
import base64
import heapq
import math
import time
import cv2
import numpy as np
from demo_math import wrap

GOAL_MIN_M = .90
GOAL_MAX_M = 1.70
ROBOT_CLEARANCE_M = .30
USER_CLEARANCE_M = .45
AREA_RADIUS_M = .60
GOAL_OPENING_OFFSET_RAD = 0.0
# Virtual open gates in the robot's docking frame (metres). Measure before real use.
GATE_NEAR_M = .18
GATE_FAR_M = .65
GATE_HALF_WIDTH_M = .35
GATE_MARGIN_M = .05


def gate_coordinates(point, dock):
    dx, dy = point[0]-dock[0], point[1]-dock[1]
    c, s = math.cos(dock[2]), math.sin(dock[2])
    return c*dx+s*dy, -s*dx+c*dy


def gate_distance(point, dock):
    x, y = gate_coordinates(point, dock)
    return math.hypot(max(GATE_NEAR_M-x, 0., x-GATE_FAR_M),
                      max(abs(y)-GATE_HALF_WIDTH_M, 0.))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def transform_pose(pose, transform):
    x, y, yaw = pose
    tx, ty, angle = transform
    c, s = math.cos(angle), math.sin(angle)
    return tx + c*x - s*y, ty + s*x + c*y, wrap(yaw + angle)


def segment_distance(point, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    length2 = dx*dx + dy*dy
    t = 0 if length2 == 0 else max(0, min(1, ((point[0]-a[0])*dx + (point[1]-a[1])*dy)/length2))
    return math.hypot(point[0]-a[0]-t*dx, point[1]-a[1]-t*dy)


class MapGrid:
    """Known free cells only. Unknown, occupied and map edges are blocked."""
    def __init__(self, data, width, height, resolution, origin):
        if width <= 0 or height <= 0 or resolution <= 0:
            raise ValueError('Invalid occupancy grid')
        self.res = resolution
        self.origin = origin
        occupancy = np.asarray(data).reshape(height, width)
        self.free = ((occupancy >= 0) & (occupancy <= 25)).astype(np.uint8)
        padded = np.pad(self.free, 1, constant_values=0)
        self.clearance = cv2.distanceTransform(padded, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1] * resolution
        # Allow for both obstacle cell extent and query position inside a cell.
        self.clearance = np.maximum(0, self.clearance - resolution * math.sqrt(2))
        self.height, self.width = self.free.shape

    @classmethod
    def from_msg(cls, msg):
        info = msg.info
        p, q = info.origin.position, info.origin.orientation
        return cls(msg.data, info.width, info.height, info.resolution, (p.x, p.y, yaw_of(q)))

    def cell(self, point):
        x, y = point[:2]
        ox, oy, angle = self.origin
        c, s = math.cos(angle), math.sin(angle)
        return (math.floor((c*(x-ox)+s*(y-oy))/self.res),
                math.floor((-s*(x-ox)+c*(y-oy))/self.res))

    def world(self, col, row):
        return transform_pose(((col+.5)*self.res, (row+.5)*self.res, 0), self.origin)[:2]

    def clear_at(self, point):
        c, r = self.cell(point)
        if 0 <= c < self.width and 0 <= r < self.height:
            return float(self.clearance[r, c])
        return 0.0

    def with_gate(self, dock):
        """Overlay the detached virtual gate; never alter the actual SLAM map."""
        rr, cc = np.ogrid[:self.height, :self.width]
        ox, oy, a = self.origin
        c, sn = math.cos(a), math.sin(a)
        x = ox+self.res*(c*(cc+.5)-sn*(rr+.5))-dock[0]
        y = oy+self.res*(sn*(cc+.5)+c*(rr+.5))-dock[1]
        c, sn = math.cos(dock[2]), math.sin(dock[2])
        forward, left = c*x+sn*y, -sn*x+c*y
        margin = GATE_MARGIN_M+self.res*math.sqrt(2)/2
        mask = ((forward >= GATE_NEAR_M-margin) & (forward <= GATE_FAR_M+margin)
                & (np.abs(left) <= GATE_HALF_WIDTH_M+margin))
        occupancy = np.where((self.free != 0) & ~mask, 0, 100)
        grid = MapGrid(occupancy,self.width,self.height,self.res,self.origin)
        grid.gate_mask = mask
        return grid

    def gate_fits(self, dock, user):
        if gate_distance(user, dock) < USER_CLEARANCE_M:
            return False
        step = self.res/2
        for x in np.linspace(GATE_NEAR_M, GATE_FAR_M, math.ceil((GATE_FAR_M-GATE_NEAR_M)/step)+1):
            for y in np.linspace(-GATE_HALF_WIDTH_M, GATE_HALF_WIDTH_M, math.ceil(2*GATE_HALF_WIDTH_M/step)+1):
                if self.clear_at(transform_pose((x,y,0), dock)) < GATE_MARGIN_M:
                    return False
        return True

    def route_clear(self, start, end, user, user_clearance=USER_CLEARANCE_M):
        # Sample the whole straight route; no global path planning in this stage.
        if segment_distance(user, start, end) < user_clearance:
            return False
        length = math.dist(start[:2], end[:2])
        n = max(1, math.ceil(length / (self.res/2)))
        for i in range(n+1):
            t = i/n
            point = (start[0]+t*(end[0]-start[0]), start[1]+t*(end[1]-start[1]))
            if self.clear_at(point) < ROBOT_CLEARANCE_M:
                return False
        return True

    def path(self, start, end, user, user_clearance=USER_CLEARANCE_M):
        """Return known-free waypoints; try a direct route before grid A*."""
        if self.route_clear(start, end, user, user_clearance):
            return [end]
        a, b = self.cell(start), self.cell(end)
        # Restrict planning to the mapped floor, including the user exclusion disk.
        ux, uy = user[:2]
        valid = self.clearance >= ROBOT_CLEARANCE_M
        rr, cc = np.ogrid[:self.height, :self.width]
        # Convert user to continuous grid coordinates (including rotated origins).
        ox, oy, angle = self.origin
        c, sn = math.cos(angle), math.sin(angle)
        gu = (c*(ux-ox)+sn*(uy-oy))/self.res
        gv = (-sn*(ux-ox)+c*(uy-oy))/self.res
        valid &= ((cc+.5-gu)**2+(rr+.5-gv)**2)*self.res**2 >= (user_clearance+self.res*.71)**2
        def ok(p):
            x,y = p
            return 0 <= x < self.width and 0 <= y < self.height and valid[y,x]
        if not ok(a) or not ok(b):
            raise ValueError('No known-free route: start or target lacks clearance')
        if not self.route_clear(start, self.world(*a), user, user_clearance) or not self.route_clear(self.world(*b), end, user, user_clearance):
            raise ValueError('No safe connection to grid cells')
        queue = [(math.dist(a,b),0.,a)]
        cost, parent = {a:0.}, {a:None}
        # Bound CPU time; never search indefinitely inside the robot lock.
        deadline = time.monotonic()+.35
        while queue:
            if time.monotonic() > deadline:
                raise ValueError('Route planning timed out; explore more or choose a nearer position')
            _,g,p = heapq.heappop(queue)
            if g != cost[p]:
                continue
            if p == b:
                break
            for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                q = p[0]+dx,p[1]+dy
                if not ok(q) or (dx and dy and (not ok((p[0]+dx,p[1])) or not ok((p[0],p[1]+dy)))):
                    continue
                n = g+math.hypot(dx,dy)
                if n < cost.get(q, math.inf):
                    parent[q],cost[q] = p,n
                    heapq.heappush(queue,(n+math.dist(q,b),n,q))
        if b not in parent:
            raise ValueError('No known-free route around obstacles')
        cells=[]
        p=b
        while p is not None:
            cells.append(self.world(*p))
            p=parent[p]
        points=[start[:2]]+cells[::-1]+[end[:2]]
        result=[]
        i=0
        while i < len(points)-1:
            j=len(points)-1
            while j>i and not self.route_clear(points[i],points[j],user,user_clearance):
                j-=1
            if j==i or time.monotonic()>deadline:
                raise ValueError('No verified route segment')
            x,y=points[j]
            yaw=end[2] if j==len(points)-1 else math.atan2(y-points[i][1],x-points[i][0])
            result.append((x,y,yaw))
            i=j
        return result

    def observation_site(self, start, user, dock, entry):
        """Find a side viewpoint with a known-free route back to the gate."""
        if self.clear_at(start) < ROBOT_CLEARANCE_M or self.clear_at(entry) < ROBOT_CLEARANCE_M:
            raise ValueError('Current or gate entry position lacks map clearance')
        ux, uy = user[:2]
        gx, gy = dock[:2]
        angle = math.atan2(gy-uy, gx-ux)
        deadline = time.perf_counter() + .8
        # Prefer the original side positions, then try more compact/wider ones.
        for offsets, fractions in (((.65, .85, 1.), (.45, .65)),
                                   ((.55, .65, .75, .85, 1., 1.2, 1.4), (.15, .3, .45, .55, .65, .8, .95))):
            candidates = []
            for side in (1, -1):
                for offset in offsets:
                    for fraction in fractions:
                        x = ux + fraction*(gx-ux) - side*offset*math.sin(angle)
                        y = uy + fraction*(gy-uy) + side*offset*math.cos(angle)
                        target = (x, y, math.atan2(uy-y, ux-x))
                        clearance = self.clear_at(target)
                        if clearance < ROBOT_CLEARANCE_M or math.dist(target[:2], user[:2]) < USER_CLEARANCE_M:
                            continue
                        candidates.append((clearance, -math.dist(start[:2], target[:2]), target))
            for _, _, target in sorted(candidates, reverse=True):
                if self.route_clear(start, target, user) and self.route_clear(target, entry, user):
                    return target
            # Keep the proven detour preference before trying additional sites.
            if fractions == (.45, .65):
                detours = [(ux+.55*(gx-ux)-side*offset*math.sin(angle),
                            uy+.55*(gy-uy)+side*offset*math.cos(angle))
                           for side in (1,-1) for offset in (.85,1.,.65)]
                detours = [(x,y,math.atan2(uy-y,ux-x)) for x,y in detours]
            else:
                detours = [target for _, _, target in sorted(candidates, reverse=True)]
            for target in detours:
                if self.clear_at(target) < ROBOT_CLEARANCE_M:
                    continue
                if time.perf_counter() > deadline:
                    raise ValueError('Observation planning time limit; more mapped space is needed')
                try:
                    self.path(start, target, user)
                    if start[:2] != entry[:2]:
                        self.path(target, entry, user)
                    # A known-free geometric path is reversible when start is entry.
                    return target
                except ValueError:
                    continue
        raise ValueError('No reachable side observation position with a safe route back to the gates')

    def choose(self, start, user, exit_distance=0.):
        # Score how much known free floor surrounds each reachable candidate.
        radius = max(1, math.ceil(AREA_RADIUS_M/self.res))
        yy, xx = np.ogrid[-radius:radius+1, -radius:radius+1]
        kernel = ((xx*self.res)**2+(yy*self.res)**2 <= AREA_RADIUS_M**2).astype(np.float32)
        kernel /= kernel.sum()
        area = cv2.filter2D(self.free.astype(np.float32), -1, kernel, borderType=cv2.BORDER_CONSTANT)
        uc, ur = self.cell(user)
        span = math.ceil(GOAL_MAX_M/self.res)+1
        stride = max(1, round(.10/self.res))
        candidates = []
        for row in range(max(0, ur-span), min(self.height, ur+span+1), stride):
            for col in range(max(0, uc-span), min(self.width, uc+span+1), stride):
                clearance = float(self.clearance[row, col])
                if clearance < ROBOT_CLEARANCE_M:
                    continue
                x, y = self.world(col, row)
                distance = math.hypot(x-user[0], y-user[1])
                if not GOAL_MIN_M <= distance <= GOAL_MAX_M:
                    continue
                # Prefer open area, then obstacle clearance, then shorter travel.
                score = (round(float(area[row, col]), 4), clearance, -math.hypot(x-start[0], y-start[1]))
                candidates.append((score, x, y))
        observation_deadline = time.perf_counter() + 2.0
        for score, x, y in sorted(candidates, reverse=True):
            if exit_distance < 0 and time.perf_counter() > observation_deadline:
                break
            if self.route_clear(start, (x, y), user):
                yaw = wrap(math.atan2(user[1]-y, user[0]-x) - GOAL_OPENING_OFFSET_RAD)
                target=(x,y,yaw)
                entry=(x+exit_distance*math.cos(yaw),y+exit_distance*math.sin(yaw),yaw)
                if exit_distance and not self.route_clear(target,entry,user):
                    continue
                if exit_distance < 0:
                    if not self.gate_fits(target,user):
                        continue
                    try:
                        self.with_gate(target).observation_site(entry, user, target, entry)
                    except ValueError:
                        continue
                return target, score[0], score[1]
        if exit_distance < 0:
            raise ValueError('No goal site with safe departure and side observation route; explore more before deployment')
        raise ValueError('No safe straight route to a free goal site. Explore more or reposition safely.')

    def preview(self, start, user, goal, waypoints=()):
        # Display a cropped map snapshot; the ROS map itself is not modified.
        image = np.where(self.free != 0, 245, 90).astype(np.uint8)
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        image[self.free.astype(bool) & (self.clearance < ROBOT_CLEARANCE_M)] = (190, 205, 220)
        if hasattr(self, 'gate_mask'):
            image[self.gate_mask] = (80, 70, 195)
        a, b, u = self.cell(start), self.cell(goal), self.cell(user)
        points = [a] + [self.cell(p) for p in waypoints] + [b]
        for first, last in zip(points, points[1:]):
            cv2.line(image, first, last, (180, 100, 25), 1)
        for point, color in [(a, (180,100,25)), (b, (45,150,15)), (u, (20,100,230))]:
            cv2.circle(image, point, max(1, round(.07/self.res)), color, -1)
        image = cv2.flip(image, 0)
        scale = min(4, 600/max(self.width, self.height))
        image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
        ok, png = cv2.imencode('.png', image)
        return 'data:image/png;base64,' + base64.b64encode(png).decode('ascii') if ok else None


