"""Live SLAM mission: placement, virtual deployment, observation and return."""
import math
import time

from demo_math import wrap, user_location, point_error
from localization import CorrectionGuard, pose_delta
from goal_control import GateControl
from mission_map import MapGrid, yaw_of, transform_pose, segment_distance, gate_coordinates, ROBOT_CLEARANCE_M, USER_CLEARANCE_M

USER_BEHIND_M = 0.30  # Measured from robot centre, not from the bumper.
POSITION_TOL_M = 0.03
ANGLE_TOL_RAD = math.radians(3)
MAX_SPEED = 0.08
TURN_SPEED = 0.30
TIMEOUT_S = 120
SEARCH_TIMEOUT_S = 110
BALL_STANDOFF_M = .55
CAMERA_FORWARD_M = 0.0  # Measure camera offset before physical capture.
CAMERA_LEFT_M = 0.0
CAMERA_YAW_RAD = 0.0
EXIT_DISTANCE_M = 0.45
EXIT_DIRECTION = -1  # Front-mounted virtual gate: reverse to release.
EXIT_SAMPLE_M = 0.05


class Mission:
    """Uses the existing Robot lock, timer, safety checks and velocity publisher."""
    def __init__(self, robot):
        from tf2_ros import Buffer, TransformListener, TransformException
        from rclpy.time import Time
        self.robot = robot
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, robot)
        self.tf_error = TransformException
        self.time_type = Time
        self.map_msg = None
        self.grid_msg = None
        self.grid = None
        self.reset()

    def reset(self):
        self.session = None
        self.initial = None
        self.user = None
        self.target = None
        self.dock_pose = None
        self.plan_start = None
        self.image = None
        self.area = self.clearance = None
        self.state = 'idle'
        self.message = 'Start a new mission before exploring.'
        self.start_pose = None
        self.entry_pose = None
        self.deploy_target = None
        self.observation_pose = None
        self.exit_path = []
        self.deployed = False
        self.retreat_complete = False
        self.operation = 'place'
        self.reverse = False
        self.remaining = []
        self.user_clearance = USER_CLEARANCE_M
        self.reached = None
        self.error = None
        self.guard = CorrectionGuard()
        self.transform = None
        self.checked_pose = None
        self.guard_transform = None
        self.local_target = None
        self.final_turn = False
        self.settle_since = None
        self.corrections = 0
        self.was_paused = False
        self.gate = GateControl()
        self.ball_position = None
        self.search_started = None
        self.search_positions = 0
        self.search_angle = 0.
        self.search_yaw = None
        self.search_wait = 0.
        self.search_missing = None
        self.auto_steps = []
        self.exit_odom = []
        self.events = []
        self.gate_grid_cache = None

    def begin(self, initial, session):
        self.reset()
        self.initial = initial
        self.session = session
        self.state = 'mapping'
        self.message = 'User start recorded. Wait for fresh SLAM data, then explore.'

    def map_transform(self):
        r = self.robot
        if self.map_msg is None or not self.map_msg.header.frame_id:
            raise ValueError('Waiting for map frame')
        try:
            t = self.tf_buffer.lookup_transform(self.map_msg.header.frame_id, r.odom_frame, self.time_type())
        except self.tf_error as exc:
            raise ValueError('Waiting for map -> odom TF') from exc
        age = (r.get_clock().now().nanoseconds - self.time_type.from_msg(t.header.stamp).nanoseconds)/1e9
        if abs(age) > 2.0:
            raise ValueError('Map transform is stale; check SLAM and robot clock')
        p, q = t.transform.translation, t.transform.rotation
        return (p.x, p.y, yaw_of(q))

    def current_pose(self):
        self.transform = self.map_transform()
        return transform_pose(self.odom_pose(), self.transform)

    def odom_pose(self):
        r = self.robot
        return (r.x,r.y,r.yaw)

    def localization_ready(self, now):
        """Check map corrections at a common odom position, not robot motion."""
        if any(self.robot.count_publishers(topic)!=1 for topic in ('/map','/odom','/scan','/cmd_vel')):
            raise ValueError('Expected one map, odom, scan and cmd_vel publisher; check diagnostics')
        self.fresh_grid()
        self.checked_pose = self.current_pose()
        if self.guard_transform is None:
            self.guard_transform = self.transform
        # Re-express the old reference at today's odom position.
        old = transform_pose(self.odom_pose(), self.guard_transform)
        new = transform_pose(self.odom_pose(), self.transform)
        self.guard.reference = old
        ready = self.guard.check(new, now)
        if self.guard.reference == new:
            self.guard_transform = self.transform
        return ready

    def to_local(self, pose):
        tx,ty,a = self.transform
        c,s = math.cos(a),math.sin(a)
        dx,dy = pose[0]-tx,pose[1]-ty
        return (c*dx+s*dy,-s*dx+c*dy,wrap(pose[2]-a))

    def set_leg(self, target, reverse, reset_attempts=True):
        self.target,self.reverse = target,reverse
        self.local_target = self.to_local(target)
        self.final_turn = False
        self.settle_since = None
        if reset_attempts:
            self.corrections = 0

    def event(self, text):
        self.events.append(text)
        self.events = self.events[-12:]

    def fresh_grid(self):
        r = self.robot
        if self.session is None or self.map_msg is None or r.map_time <= self.session+.2 or time.monotonic()-r.map_time >= 8:
            raise ValueError('Waiting for a fresh map from this SLAM session')
        if self.grid_msg is not self.map_msg:
            self.grid = MapGrid.from_msg(self.map_msg)
            self.grid_msg = self.map_msg
        return self.grid

    def navigation_grid(self):
        grid = self.fresh_grid()
        if not self.deployed or self.dock_pose is None:
            return grid
        key = (grid, self.dock_pose)
        if self.gate_grid_cache is None or self.gate_grid_cache[0] != key:
            self.gate_grid_cache = (key, grid.with_gate(self.dock_pose))
        return self.gate_grid_cache[1]

    def docking_leg(self):
        return self.operation == 'deploy' or (self.operation == 'return_goal'
                and not self.remaining and self.target == self.dock_pose)

    def check_corridor(self, pose, target, dock):
        # Only the straight axial release/attachment segment may enter the virtual exclusion.
        for p in (pose, target):
            x,y = gate_coordinates(p, dock)
            if not -EXIT_DISTANCE_M-.08 <= x <= .04 or abs(y) > .06 or abs(wrap(p[2]-dock[2])) > math.radians(6):
                raise ValueError('Docking corridor misaligned; stop and inspect')

    def anchor_user(self, session):
        r = self.robot
        if self.session != session or self.initial is None:
            raise ValueError('Start a new mission first')
        self.fresh_grid()
        if not self.localization_ready(time.monotonic()):
            raise ValueError('SLAM correction settling; try again when stable')
        pose = self.checked_pose if self.checked_pose is not None else self.current_pose()
        if self.user is None:
            if math.hypot(r.x-self.initial[0], r.y-self.initial[1]) > .05 or abs(wrap(r.yaw-self.initial[2])) > .15:
                raise ValueError('Robot moved before user was anchored. Restart mission at the user.')
            # Transform initial odometry pose using current SLAM correction.
            angle = wrap(pose[2]-r.yaw)
            c, s = math.cos(angle), math.sin(angle)
            dx, dy = self.initial[0]-r.x, self.initial[1]-r.y
            start = (pose[0]+c*dx-s*dy, pose[1]+s*dx+c*dy, wrap(self.initial[2]+angle))
            self.start_pose = start
            self.user = user_location(*start, behind_m=USER_BEHIND_M)
        return pose

    def prepare_explore(self, session):
        if self.deployed:
            raise ValueError('Finish virtual gate retrieval or restart mission before exploring')
        self.anchor_user(session)
        self.target = self.dock_pose = self.image = None
        self.area = self.clearance = None
        self.state = 'exploring'
        self.message = 'Exploring. Stop when the room is mapped; keep SLAM running.'

    def plan(self, session):
        if self.deployed:
            raise ValueError('Virtual gates already deployed; retrieve them or restart mission')
        self.entry_pose = self.observation_pose = None
        self.ball_position = None
        self.gate.ball = False  # New round assumes the user has removed the virtual ball.
        self.exit_path = []
        self.retreat_complete = False
        self.target = self.dock_pose = self.image = None
        self.area = self.clearance = None
        self.state = 'planning'
        try:
            start = self.anchor_user(session)
            grid = self.fresh_grid()
            self.target, self.area, self.clearance = grid.choose(start, self.user, EXIT_DIRECTION*EXIT_DISTANCE_M)
            self.plan_start = start
            self.image = grid.preview(start, self.user, self.target)
        except ValueError as exc:
            self.state = 'no_plan'
            self.message = str(exc)
            raise
        self.state = 'planned'
        self.message = 'Goal selected. Review map and press Drive to Goal.'
        return self.message

    def start_drive(self, session):
        r = self.robot
        if self.target is None or self.state != 'planned':
            raise ValueError('Select a new goal site first')
        pose = self.anchor_user(session)
        if not self.fresh_grid().route_clear(pose, self.target, self.user):
            raise ValueError('Route is no longer clear. Select goal again.')
        if math.dist(pose[:2], self.plan_start[:2]) > .10:
            raise ValueError('Robot moved since planning. Select goal again.')
        return self.start_route('place', pose, [(self.target, False)])

    def start_route(self, operation, pose, legs, user_clearance=USER_CLEARANCE_M):
        # One velocity publisher and the same stop/heartbeat logic for every test.
        raw = self.fresh_grid()
        grid = self.navigation_grid()
        previous = pose
        expanded = []
        for index, (target, reverse) in enumerate(legs):
            # Ignore ONLY the virtual overlay on the final controlled docking segment.
            corridor = operation == 'deploy' or (operation == 'return_goal' and index == len(legs)-1 and target == self.dock_pose)
            if corridor:
                self.check_corridor(previous,target,self.dock_pose)
                if not raw.route_clear(previous,target,self.user,user_clearance):
                    raise ValueError('Docking/departure route blocked; no motion started')
                path = [target]
            else:
                path = grid.path(previous,target,self.user,user_clearance)
            expanded.extend((p,reverse) for p in path)
            previous = target
        legs = expanded
        r = self.robot
        self.operation = operation
        self.user_clearance = user_clearance
        self.set_leg(*legs[0])
        self.remaining = list(legs[1:])
        self.image = grid.preview(pose, self.user, legs[-1][0], [p for p, _ in legs[:-1]])
        self.reached = self.error = None
        if operation != 'place':
            self.area = self.clearance = None
        r.start_x, r.start_y = r.x, r.y
        r.start_time = time.monotonic()
        if r.mode != 'mission_place':
            r.last_heartbeat = r.start_time
        self.was_paused = False
        self.state = 'driving'
        self.message = f'{operation}: driving'
        r.mode = 'mission_place'
        r.message = self.message
        return self.message

    def deploy(self, session):
        pose = self.anchor_user(session)
        if self.state=='stopped' and self.deployed and not self.retreat_complete and self.deploy_target is not None:
            return self.start_route('deploy',pose,[(self.deploy_target,EXIT_DIRECTION<0)])
        if self.state != 'placed' or self.dock_pose is None or self.deployed or not self.gate.attached:
            raise ValueError('Reach the goal site first')
        if math.dist(pose[:2], self.dock_pose[:2]) > .05 or abs(wrap(pose[2]-self.dock_pose[2])) > .10:
            raise ValueError('Robot moved away from saved gate pose')
        x, y, yaw = pose
        entry = (x+EXIT_DIRECTION*EXIT_DISTANCE_M*math.cos(yaw),
                 y+EXIT_DIRECTION*EXIT_DISTANCE_M*math.sin(yaw), yaw)
        raw = self.fresh_grid()
        if not raw.gate_fits(pose,self.user):
            raise ValueError('Not enough known-free space for virtual gates and departure')
        try:
            raw.with_gate(pose).observation_site(entry, self.user, pose, entry)
        except ValueError as exc:
            raise ValueError(f'Deployment cancelled: {exc}. Explore again before detaching gates.') from exc
        self.dock_pose = pose
        result = self.start_route('deploy', pose, [(entry, EXIT_DIRECTION < 0)])
        self.entry_pose = None
        self.deploy_target = entry
        self.exit_path = [pose]
        self.exit_odom = [self.odom_pose()]
        try:
            self.gate.deploy()
        except Exception:
            self.robot.stop('Gate deployment failed')
            raise
        self.event("SIM: gate opened and unlocked")
        self.deployed = True  # Software only; no servo output.
        self.retreat_complete = False
        self.image = self.navigation_grid().preview(pose,self.user,entry)
        self.message = 'SIMULATION: gates opened/unlocked; reversing away'
        return self.message

    def observe(self, session):
        pose = self.anchor_user(session)
        if not self.deployed or not self.retreat_complete:
            raise ValueError('Complete virtual deployment first')
        grid = self.navigation_grid()
        try:
            target = grid.observation_site(pose, self.user, self.dock_pose, self.entry_pose)
        except ValueError as exc:
            raise ValueError(f'Observation unavailable: {exc}. Gates still deployed; return to goal if safe, or restart a virtual mission.') from exc
        return self.start_route('observe', pose, [(target, False)])

    def return_goal(self, session):
        pose = self.anchor_user(session)
        if not self.deployed or not self.retreat_complete or not self.entry_pose:
            raise ValueError('Complete virtual deployment first')
        # Approach the recorded entry, align, then retrace the straight departure.
        # The intermediate recorded samples are retained for inspection.
        legs = [(self.entry_pose, False), (self.dock_pose, EXIT_DIRECTION > 0)]
        return self.start_route('return_goal', pose, legs)

    def return_user(self, session):
        pose = self.anchor_user(session)
        grid = self.navigation_grid()
        ux, uy = self.user
        angle = self.start_pose[2]
        candidates = []
        for offset in (0,.45,-.45,.85,-.85,1.3,-1.3):
            a = angle + offset
            x, y = ux+.65*math.cos(a), uy+.65*math.sin(a)
            target = (x,y,math.atan2(uy-y,ux-x))
            if grid.clear_at(target) >= ROBOT_CLEARANCE_M:
                candidates.append(target)
        for target in candidates:
            try:
                return self.start_route('return_user',pose,[(target,False)])
            except ValueError:
                continue
        raise ValueError('No safe known-free return route to user')

    def auto_setup(self, session):
        self.plan(session)
        self.auto_steps = ['deploy','observe']
        try:
            return self.start_drive(session)
        except ValueError:
            self.auto_steps = []
            raise

    def record(self, session):
        if self.state != 'observing':
            raise ValueError('Reach observation position first')
        self.anchor_user(session)
        return self.robot.camera.start_observation()

    def find_ball(self, session, automatic=False):
        pose = self.anchor_user(session)
        if not self.deployed or not self.retreat_complete:
            raise ValueError('Deploy gates and finish departure first')
        self.require_camera()
        self.ball_position = None
        self.auto_steps = ['return_goal','collect','return_user'] if automatic else []
        self.search_positions = 1
        self.search_started = time.monotonic()
        return self.begin_search('find_ball')

    def auto_retrieve(self, session):
        return self.find_ball(session, True)

    def require_camera(self):
        v = self.robot.camera.status() if self.robot.camera else {}
        if not v.get('connected') or not v.get('calibrated'):
            raise ValueError('Connect and calibrate camera at 40 cm first')
        return v

    def begin_search(self, operation):
        r = self.robot
        self.operation = operation
        self.state = 'searching'
        self.search_angle = 0.
        self.search_yaw = self.odom_pose()[2]
        self.search_wait = time.monotonic()+.5
        self.search_missing = None
        self.search_step = 0.
        self.candidate_since = None
        self.candidate_frame = None
        self.candidate_count = 0
        self.candidate_point = None
        self.candidate_cooldown = 0.
        self.target = None
        self.message = 'Scanning slowly for a stable orange ball'
        r.mode = 'mission_place'
        r.start_time = time.monotonic()
        r.last_heartbeat = r.start_time
        r.message = self.message
        r.publish()
        return self.message

    def ball_world(self, pose, vision):
        ball = vision.get('ball')
        if not ball or not vision.get('stable_ball') or not ball.get('distance_cm'):
            return None
        focal = vision.get('focal_px')
        depth = ball['distance_cm']/100.
        if not focal or not .15 <= depth <= 2.5:
            return None
        left = -(ball['x']-vision['width']/2)*depth/focal
        camera = transform_pose((CAMERA_FORWARD_M,CAMERA_LEFT_M,CAMERA_YAW_RAD),pose)
        return transform_pose((depth,left,0),camera)[:2]

    def collect(self, session):
        pose = self.anchor_user(session)
        if self.deployed or not self.gate.attached or self.ball_position is None or self.gate.ball:
            raise ValueError('Find ball and retrieve virtual gates first')
        self.require_camera()
        return self.approach_ball(pose, self.ball_position, 'ball_area')

    def approach_ball(self, pose, ball, operation):
        grid = self.navigation_grid()
        angle = math.atan2(ball[1]-pose[1],ball[0]-pose[0])
        for offset in (0,.45,-.45,.9,-.9,1.57,-1.57,math.pi):
            a = angle+offset
            target = (ball[0]-BALL_STANDOFF_M*math.cos(a),ball[1]-BALL_STANDOFF_M*math.sin(a),a)
            if grid.clear_at(target) < ROBOT_CLEARANCE_M:
                continue
            try:
                return self.start_route(operation,pose,[(target,False)])
            except ValueError:
                continue
        raise ValueError('Ball is outside a safe reachable collection area')

    def search_tick(self, now, pose):
        r=self.robot
        if self.navigation_grid().clear_at(pose) < ROBOT_CLEARANCE_M:
            raise ValueError('Unsafe ball-search position near gate or obstacle')
        if now-self.search_started > SEARCH_TIMEOUT_S:
            raise ValueError('Ball not found before search timeout')
        v=r.camera.status()
        if not v.get('connected') or v.get('frame_age_s',99)>.9:
            r.publish()
            if self.search_missing is None:
                self.search_missing=now
            if now-self.search_missing>7:
                raise ValueError('Camera unavailable for 7 seconds')
            self.message='Camera delayed; waiting while stopped'
            return
        self.search_missing=None
        yaw=self.odom_pose()[2]
        delta=abs(wrap(yaw-self.search_yaw))
        self.search_yaw=yaw
        self.search_angle+=delta
        self.search_step+=delta
        candidate = self.ball_world(pose,v)
        seen = v.get('ball') or v.get('ball_candidate')
        # Stop on a possible ball, then confirm on distinct fresh frames.
        if seen and now>=self.candidate_cooldown and self.candidate_since is None:
            self.candidate_since=now
            self.candidate_frame=v.get('frame_seq')
            self.candidate_count=0
            self.candidate_point=None
        if self.candidate_since is not None:
            r.publish()
            r.message=self.message='Confirming ball while stopped'
            frame=v.get('frame_seq')
            if candidate is not None and frame!=self.candidate_frame and now-self.candidate_since>=.25:
                if self.candidate_point is None or math.dist(self.candidate_point,candidate)>.20:
                    self.candidate_count=1
                else:
                    self.candidate_count+=1
                self.candidate_point=candidate
                self.candidate_frame=frame
                if self.candidate_count>=2:
                    self.ball_position=candidate
                    self.event(f'Ball estimate: {candidate[0]:.2f}, {candidate[1]:.2f} m')
                    if self.operation=='find_ball':
                        self.state='ball_found'
                        self.complete('Ball position saved; retrieve gates next')
                    else:
                        self.approach_ball(pose,candidate,'capture')
                    return
            if now-self.candidate_since<1.8:
                return
            self.candidate_since=None
            self.candidate_cooldown=now+.6
        if now<self.search_wait:
            r.publish()
            return
        if self.search_angle>=2*math.pi:
            r.publish()
            if self.operation=='reacquire' or self.search_positions>=3:
                raise ValueError('Ball not found; check camera or scan area')
            grid=self.navigation_grid()
            options=[]
            for i in range(8):
                a=i*math.pi/4
                p=(pose[0]+.55*math.cos(a),pose[1]+.55*math.sin(a),a)
                if math.dist(p[:2],self.user)<=2.0 and grid.route_clear(pose,p,self.user):
                    options.append((grid.clear_at(p),p))
            if not options:
                raise ValueError('No safe additional ball-search viewpoint')
            self.search_positions+=1
            self.start_route('search_relocate',pose,[(max(options)[1],False)])
            return
        if self.search_step>.35:
            self.search_step=0.
            self.search_wait=now+.45
            r.publish()
        elif r.nearest < ROBOT_CLEARANCE_M:
            raise ValueError('Insufficient LiDAR clearance to scan')
        else:
            r.publish(0,.24)

    def complete(self, message):
        r=self.robot
        self.message=message
        self.event(message)
        heartbeat=r.last_heartbeat
        r.stop(message)
        if self.auto_steps:
            step=self.auto_steps.pop(0)
            try:
                getattr(self,step)(self.session)
                r.last_heartbeat=heartbeat  # Do not extend the browser watchdog.
            except (ValueError,RuntimeError) as exc:
                self.auto_steps=[]
                self.state='stopped'
                self.message=f'Auto stopped before {step}: {exc}'
                r.stop(self.message)

    def finish_leg(self, pose):
        r = self.robot
        r.publish()
        if self.remaining:
            self.set_leg(*self.remaining.pop(0))
            return
        self.reached=pose
        self.error=pose_delta(pose,self.target)
        if self.operation=='place':
            self.dock_pose=pose
            self.state='placed'
            message='Virtual goal pose reached. No servo command sent.'
        elif self.operation=='deploy':
            self.entry_pose=pose
            self.exit_path.append(pose)
            self.exit_odom.append(self.odom_pose())
            self.retreat_complete=True
            self.state='deployed'
            message='Virtual gates deployed. Reverse departure and gate exclusion saved.'
        elif self.operation=='observe':
            self.observation_pose=pose
            self.state='observing'
            message='Observation position reached. Start recording, then finish exercise and find ball.'
        elif self.operation=='return_goal':
            self.gate.retrieve()
            self.deployed=False
            self.retreat_complete=False
            self.state='placed'
            message='SIM: docking reached, gates locked and folded.'
        elif self.operation=='search_relocate':
            heartbeat=r.last_heartbeat
            self.begin_search('find_ball')
            r.last_heartbeat=heartbeat
            return
        elif self.operation=='ball_area':
            self.search_started=time.monotonic()
            heartbeat=r.last_heartbeat
            self.begin_search('reacquire')
            r.last_heartbeat=heartbeat
            return
        elif self.operation=='capture':
            # Do not attempt physical capture or close anything around an object yet.
            v=self.require_camera()
            b=self.ball_world(pose,v)
            if b is None or math.dist(b,self.ball_position)>.25:
                raise ValueError('Ball moved or is no longer visible; find it again')
            self.gate.capture()
            self.state='ball_collected'
            message='SIM: ball collected at safe stand-off; no physical capture'
        else:
            self.state='at_user'
            message='User stand-off reached; simulated delivery complete' if self.gate.ball else 'User stand-off reached'
        self.complete(message)

    def tick(self, now):
        r=self.robot
        if self.operation=='search_relocate' and now-self.search_started>SEARCH_TIMEOUT_S:
            r.stop('Mission: ball search timeout')
            return
        if now-r.start_time>TIMEOUT_S:
            r.stop('Mission: motion timeout')
            return
        try:
            if not self.localization_ready(now):
                self.was_paused=True
                self.settle_since=None
                r.publish()
                r.message=self.message='SLAM correction: paused until stable'
                return
            grid=self.fresh_grid()
            pose=self.checked_pose if self.checked_pose is not None else self.current_pose()
            if self.state=='searching':
                if self.was_paused:
                    self.was_paused=False
                    self.candidate_since=None
                    self.search_yaw=self.odom_pose()[2]
                self.search_tick(now,pose)
                return
            if self.was_paused:
                self.set_leg(self.target,self.reverse,False)
                self.was_paused=False
            # Follow a frozen odom target; never steer directly from a jumping map pose.
            local=self.odom_pose()
            desired=self.to_local(self.target)
            change=pose_delta(desired,self.local_target)
            if change[0]>.07 or change[1]>math.radians(6):
                r.publish()
                self.set_leg(self.target,self.reverse,False)
                self.message='Updated local target after SLAM correction'
                return
            actual_target=transform_pose(self.local_target,self.transform)
            corridor = self.docking_leg()
            if corridor:
                self.check_corridor(pose,actual_target,self.dock_pose)
            else:
                grid = self.navigation_grid()
            if not grid.route_clear(pose,actual_target,self.user,self.user_clearance):
                raise ValueError('Current route blocked or too close to user; choose action again')
            if self.operation=='deploy' and math.dist(local[:2],self.exit_odom[-1][:2])>=EXIT_SAMPLE_M:
                self.exit_path.append(pose)
                self.exit_odom.append(local)
            gx,gy,yaw=self.local_target
            distance,heading=point_error(*local,gx,gy)
            if self.reverse:
                heading=wrap(heading+math.pi)
            # Hysteresis: do not repeatedly spin back toward tiny residual errors.
            if distance<=POSITION_TOL_M:
                self.final_turn=True
            if self.final_turn and distance>.06:
                self.final_turn=False
                self.settle_since=None
            if r.nearest is None or r.nearest<ROBOT_CLEARANCE_M:
                raise ValueError('Obstacle inside clearance envelope')
            if corridor:
                # Track the docking axis, not the bearing to a tiny residual error.
                # Never spin or reverse direction inside this corridor.
                along, lateral = gate_coordinates(local, self.local_target)
                direction = -1 if self.reverse else 1
                remaining = -direction*along
                error = wrap(yaw-local[2])
                if remaining < -.025:
                    raise ValueError('Docking target overshot; inspect')
                if remaining <= .018:
                    r.publish()
                    if distance > POSITION_TOL_M or abs(error)>ANGLE_TOL_RAD:
                        raise ValueError('Docking position/heading outside tolerance; inspect')
                    if self.settle_since is None:
                        self.settle_since=now
                    if now-self.settle_since>=.35:
                        if pose_delta(pose,self.target)[0]>.05 or pose_delta(pose,self.target)[1]>math.radians(5):
                            raise ValueError('Docking map target changed; inspect')
                        self.finish_leg(pose)
                    return
                self.settle_since=None
                if (r.rear if self.reverse else r.front)<=ROBOT_CLEARANCE_M:
                    raise ValueError('Obstacle in docking direction')
                offset=max(-.045,min(.045,-direction*1.5*lateral))
                speed=min(.04,max(.012,.65*remaining))
                r.publish(direction*speed,max(-.10,min(.10,1.5*(error+offset))))
                return
            if self.final_turn:
                error=wrap(yaw-local[2])
                if abs(error)<=ANGLE_TOL_RAD:
                    r.publish()
                    if self.settle_since is None:
                        self.settle_since=now
                    if now-self.settle_since>=.35:
                        error_m,error_rad=pose_delta(pose,self.target)
                        if error_m>.05 or error_rad>math.radians(5):
                            if self.corrections>=2:
                                raise ValueError('Map target tolerance not reached after two corrections')
                            self.corrections+=1
                            self.set_leg(self.target,self.reverse,False)
                        else:
                            self.finish_leg(pose)
                    return
                self.settle_since=None
                r.message=self.message=f'Final orientation: {math.degrees(error):+.1f} deg'
                r.publish(0,max(-TURN_SPEED,min(TURN_SPEED,1.3*error)))
                return
            self.settle_since=None
            if abs(heading)>.22:
                r.message=self.message='Turning toward goal'
                r.publish(0,max(-TURN_SPEED,min(TURN_SPEED,1.2*heading)))
            elif (r.rear if self.reverse else r.front)<=ROBOT_CLEARANCE_M:
                raise ValueError('Obstacle in travel direction')
            else:
                r.message=self.message=f'Driving: {distance:.2f} m left'
                limit=.04 if self.reverse or self.operation=='deploy' else MAX_SPEED
                speed=min(limit,max(.018,.65*distance))
                r.publish(-speed if self.reverse else speed,max(-.15,min(.15,.9*heading)))
        except ValueError as exc:
            r.stop('Mission: '+str(exc))

    def stopped(self, message):
        if self.state in ('driving','searching'):
            self.state='stopped'
            self.message=message
            self.auto_steps=[]
            self.event(message)

    def status(self):
        def fmt(pose):
            return [round(v, 3) for v in pose] if pose is not None else None
        return {'state': self.state, 'message': self.message, 'session': self.session,
                'user_odom': fmt(user_location(*self.initial, behind_m=USER_BEHIND_M)) if self.initial else None,
                'user': fmt(self.user), 'target': fmt(self.target), 'dock_pose': fmt(self.dock_pose),
                'area': self.area, 'clearance': self.clearance, 'image': self.image,
                'start_pose': fmt(self.start_pose), 'entry_pose': fmt(self.entry_pose),
                'observation_pose': fmt(self.observation_pose), 'reached': fmt(self.reached),
                'error': fmt(self.error), 'exit_path': [fmt(p) for p in self.exit_path],
                'exit_odom': [fmt(p) for p in self.exit_odom],
                'deployed': self.deployed, 'retreat_complete': self.retreat_complete,
                'ball_position': fmt(self.ball_position), 'gate_attached': self.gate.attached,
                'gate_closed': self.gate.closed, 'virtual_ball': self.gate.ball,
                'events': list(self.events), 'auto_steps': list(self.auto_steps),
                'localization_fault': self.guard.fault}
