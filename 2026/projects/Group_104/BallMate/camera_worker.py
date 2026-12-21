"""ROS camera: independent reception and bounded latest-frame processing."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from collections import Counter


def clipped_funnel(contour, mask, cfg):
    """Reconstruct a side-clipped ellipse from its real curved edge, not the frame edge."""
    import cv2
    import numpy as np
    h,w=mask.shape
    bx,by,bw,bh=cv2.boundingRect(contour)
    left,right=bx<=0,bx+bw>=w
    if left==right or by<=0 or by+bh>=h:
        return None
    # Remove the artificial straight boundary introduced by cropping.
    actual=np.zeros_like(mask)
    cv2.drawContours(actual,[contour],-1,255,-1)
    dense,_=cv2.findContours(actual,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    points=dense[0].reshape(-1,2)
    points=points[(points[:,0]>2)&(points[:,0]<w-3)]
    if len(points)<12: return None
    reference=cfg['docking_partial_reference_radius']

    def evaluate(sample, robust=False):
        try:
            (x,y),(a,b),angle=cv2.fitEllipse(sample.astype(np.float32))
        except cv2.error:
            return None
        if not all(math.isfinite(v) for v in (x,y,a,b,angle)) or min(a,b)<=0: return None
        radius=max(a,b)/2
        if not .60*reference<=radius<=1.45*reference or min(a,b)/max(a,b)<.65: return None
        if y>h*cfg['funnel_max_center_y_fraction'] or not 0<y<h: return None
        theta=math.radians(angle); dx=points[:,0]-x;dy=points[:,1]-y
        u=(dx*math.cos(theta)+dy*math.sin(theta))/(a/2)
        v=(-dx*math.sin(theta)+dy*math.cos(theta))/(b/2)
        residual=abs(np.hypot(u,v)-1)
        # A connected orange bracket may add outliers to an otherwise good arc.
        inliers=residual<=.055 if robust else np.ones(len(points),dtype=bool)
        if robust:
            if inliers.mean()<.65: return None
        elif np.quantile(residual,.90)>.075 or np.median(residual)>.03: return None
        phases=np.sort(np.arctan2(v[inliers],u[inliers]))
        gaps=np.diff(np.r_[phases,phases[0]+2*math.pi])
        if 2*math.pi-max(gaps)<math.radians(150): return None
        predicted=np.zeros_like(mask)
        cv2.ellipse(predicted,((x,y),(a,b),angle),255,-1)
        intersection=cv2.countNonZero(cv2.bitwise_and(predicted,actual))
        union=cv2.countNonZero(cv2.bitwise_or(predicted,actual))
        visible=cv2.countNonZero(predicted)/(math.pi*a*b/4)
        if not .43<=visible<=.99 or not union or intersection/union<.85: return None
        return (x,y,radius,intersection/union,visible,[float(a),float(b),float(angle)]), (float(inliers.mean())-float(np.median(residual[inliers]))*3, intersection/union)

    result=evaluate(points)
    if result is not None: return result[0]
    # Fixed seed and bounded number of hypotheses: reproducible, no unbounded search.
    rng=np.random.default_rng(42)
    best=None
    for _ in range(100):
        candidate=evaluate(points[rng.choice(len(points),12,replace=False)],True)
        if candidate is not None and (best is None or candidate[1]>best[1]):
            best=candidate
    return best[0] if best is not None else None


def detect_funnel(image, cfg):
    """Find a saturated red/orange round object, not the floor."""
    import cv2
    import numpy as np

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    h, w = image.shape[:2]
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    choices = []
    reference=cfg.get('docking_partial_reference_radius')

    def plausible(contour, radius, mask, ellipse=None, center=None):
        if not reference: return True
        if not .60*reference<=radius<=1.45*reference: return False
        if 'docking_reference_hue' not in cfg: return True
        region=np.zeros_like(mask)
        cv2.drawContours(region,[contour],-1,255,-1)
        if ellipse is not None:
            fitted=np.zeros_like(mask)
            cv2.ellipse(fitted,(center,tuple(ellipse[:2]),ellipse[2]),255,-1)
            region &= fitted
        hue=hsv[:,:,0][(region!=0)&(mask!=0)].astype(np.int16)
        if not len(hue): return False
        delta=(hue-cfg['docking_reference_hue']+90)%180-90
        return abs(float(np.median(delta)))<=cfg['docking_hue_tolerance']
    # Keep the calibrated hue range. Try stricter saturation to separate warm
    # background, and a conservative shadow filter if the normal mask fails.
    for mode, saturation, value in (
            ('normal', cfg['hsv_low'][1], cfg['hsv_low'][2]),
            ('saturated', max(cfg['hsv_low'][1], cfg.get('funnel_strong_saturation',180)), cfg['hsv_low'][2]),
            ('shadow', min(cfg['hsv_low'][1],cfg.get('funnel_shadow_saturation',110)),
             min(cfg['hsv_low'][2],cfg.get('funnel_shadow_value',30)))):
        low = (cfg['hsv_low'][0], saturation, value)
        red_low = (cfg['hsv_red_low'][0], saturation, value)
        mask = cv2.inRange(hsv, low, tuple(cfg['hsv_high']))
        mask |= cv2.inRange(hsv, red_low, tuple(cfg['hsv_red_high']))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < cfg['min_area']:
                continue
            (x, y), radius = cv2.minEnclosingCircle(contour)
            bx, by, bw, bh = cv2.boundingRect(contour)
            # Test actual contour pixels, not the extrapolated enclosing circle.
            # A complete, slightly elliptical funnel can have y-radius < 0.
            if bx <= 0 or by <= 0 or bx+bw >= w or by+bh >= h:
                if not reference or area<.30*math.pi*(.60*reference)**2: continue
                partial=clipped_funnel(contour,mask,cfg)
                if partial is None: continue
                x,y,radius,quality,visible,ellipse=partial
                if not plausible(contour,radius,mask,ellipse,(x,y)): continue
                perimeter=cv2.arcLength(contour,True)
                choices.append((area*quality*.85,contour,x,y,radius,area,4*math.pi*area/perimeter**2,area/(math.pi*radius**2),mask,mode,ellipse))
                continue
            if radius <= 0 or y > h * cfg['funnel_max_center_y_fraction']: continue
            perimeter = cv2.arcLength(contour, True)
            if perimeter <= 0:
                continue
            circularity = 4 * math.pi * area / perimeter**2
            fill = area / (math.pi * radius**2)
            min_c = max(cfg['min_circularity'], .60) if mode == 'shadow' else cfg['min_circularity']
            min_f = max(cfg['min_fill'], .60) if mode == 'shadow' else cfg['min_fill']
            if circularity >= min_c and fill >= min_f and plausible(contour,radius,mask):
                choices.append((area*circularity*fill, contour, x, y, radius, area, circularity, fill, mask, mode, None))
    choices.sort(key=lambda item: item[0], reverse=True)
    if not choices:
        return None
    best = choices[0]
    # The same object may appear in several masks. Distinct comparable objects
    # remain ambiguous; never pick one merely because its filter came first.
    for other in choices[1:]:
        if other[0] < best[0]*.65:
            break
        if math.hypot(other[2]-best[2],other[3]-best[3]) > .35*best[4]:
            return None
    _, contour, x, y, radius, area, circularity, fill, mask, mode, partial_ellipse = best

    # Measure only the selected object's bounding box; avoid a full-image float copy.
    bx, by, bw, bh = cv2.boundingRect(contour)
    region = np.zeros((bh, bw), dtype=np.uint8)
    cv2.drawContours(region, [contour], -1, 255, -1, offset=(-bx, -by))
    if partial_ellipse is not None:
        fitted=np.zeros_like(region)
        cv2.ellipse(fitted,((x-bx,y-by),tuple(partial_ellipse[:2]),partial_ellipse[2]),255,-1)
        region &= fitted
    region &= mask[by:by+bh, bx:bx+bw]
    pixels = hsv[by:by+bh, bx:bx+bw][region != 0]
    if len(pixels) < cfg['min_area']:
        return None
    # Integer hue unwrapping and small histograms preserve the red boundary.
    hue = (pixels[:, 0].astype(np.int16)+90)%180
    channels = (hue, pixels[:, 1], pixels[:, 2])
    stats = []
    for values in channels:
        histogram = np.bincount(values, minlength=256).cumsum()
        ranks = np.array([.05, .50, .95]) * (len(values)-1)
        lo = np.searchsorted(histogram, np.floor(ranks), side='right')
        hi = np.searchsorted(histogram, np.ceil(ranks), side='right')
        stats.append(lo + (hi-lo)*(ranks-np.floor(ranks)))
    values = np.array(stats).T
    values[:, 0] = (values[:, 0]-90)%180
    ellipse = partial_ellipse
    if ellipse is None and len(contour) >= 5:
        _, (a,b), angle = cv2.fitEllipse(contour)
        ellipse = [float(a),float(b),float(angle)]
    return dict(x=float(x),y=float(y),radius=float(radius),diameter=float(2*radius),area=float(area),
                circularity=float(circularity),fill=float(fill),hsv_low=values[0].tolist(),
                hsv_median=values[1].tolist(),hsv_high=values[2].tolist(),ellipse=ellipse,pixel_count=len(pixels),filter_mode=mode,partial=partial_ellipse is not None)


def atomic(path, data):
    tmp = path.with_suffix('.tmp')
    tmp.write_bytes(data)
    os.replace(tmp, path)


def header_age_allowed(stamp, age, cfg):
    return (math.isfinite(stamp) and stamp > 0 and math.isfinite(age)
            and -0.1 <= age <= cfg['camera_header_max_age'])


class LatestFrame:
    """One slot. ROS reception never waits for image processing or disk I/O."""
    def __init__(self):
        self.lock = threading.Lock()
        self.frame = None
        self.info = None
        self.received = 0
        self.replaced = 0
        self.last_age = None

    def put(self, message, received, ros_time):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec/1e9
        with self.lock:
            self.received += 1
            self.replaced += int(self.frame is not None)
            self.last_age = ros_time - stamp
            self.frame = (message, received, stamp, self.last_age)

    def take(self):
        with self.lock:
            frame, self.frame = self.frame, None
            return frame, self.info

    def set_info(self, info):
        with self.lock:
            self.info = info

    def counters(self):
        with self.lock:
            return self.received, self.replaced, self.last_age


def process_frame(frame, info, previous, seq, cfg, clock=time.monotonic):
    """Validate actual frame age, decode once, and retain the original ROS JPEG."""
    import cv2
    import numpy as np
    msg, received, stamp, header_age = frame
    key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
    if previous is not None and key <= previous:
        return None, 'out_of_order'
    elapsed = clock()-received
    if not 0 <= elapsed <= cfg['camera_timeout']:
        return None, 'receipt_age'
    if not header_age_allowed(stamp, header_age+elapsed, cfg):
        return None, 'header_age'
    jpeg = bytes(msg.data)
    if len(jpeg)>cfg['jpeg_max_bytes'] or not (jpeg.startswith(b'\xff\xd8') and jpeg.endswith(b'\xff\xd9')):
        return None, 'jpeg_invalid'
    try:
        image = cv2.imdecode(np.frombuffer(jpeg,np.uint8),cv2.IMREAD_COLOR)
    except cv2.error:
        return None, 'decode'
    if image is None:
        return None, 'decode'
    if image.shape[:2] != (cfg['camera_height'], cfg['camera_width']):
        return None, 'dimensions'
    if cfg.get('camera_mode') == 'ball':
        detector = globals().get('detect_ball')
        if detector is None:
            from ball_vision import detect_ball as detector
        result = detector(image,cfg)
    else:
        result = detect_funnel(image,cfg)
    elapsed = clock()-received
    if not 0 <= elapsed <= cfg['camera_timeout']:
        return None, 'receipt_age'
    if not header_age_allowed(stamp, header_age+elapsed, cfg):
        return None, 'header_age'
    meta = dict(seq=seq,stamp=stamp,received=received,detection=result,camera_info=info,
                width=image.shape[1],height=image.shape[0],header_age_at_receipt=header_age,
                processing_age=elapsed)
    return (key,meta,jpeg), None


def camera_driver_command(cfg):
    return ['ros2','run','usb_cam','usb_cam_node_exe','--ros-args',
            '-p','video_device:='+cfg['camera_device'],'-p','pixel_format:='+cfg['camera_pixel_format'],
            '-p','image_width:='+str(cfg['camera_width']),'-p','image_height:='+str(cfg['camera_height']),
            '-p','framerate:='+str(cfg['camera_fps']),'-p','brightness:='+str(cfg['camera_brightness'])]


def run(cfg, directory, parent):
    import cv2
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import CompressedImage, CameraInfo

    cv2.setNumThreads(1)
    folder = Path(directory)
    stop = threading.Event()
    slot = LatestFrame()
    rejected = Counter()
    driver = node = executor = receiver = None
    receive_error = []
    accepted = 0
    reason = 'Waiting for compressed image messages'
    next_report = 0.

    def interrupt(*_):
        stop.set()

    def receive(msg):
        slot.put(msg, time.monotonic(), node.get_clock().now().nanoseconds/1e9)

    def receive_info(msg):
        slot.set_info(dict(width=msg.width,height=msg.height,k=list(msg.k),d=list(msg.d),model=msg.distortion_model))

    def spin():
        try:
            while not stop.is_set():
                executor.spin_once(timeout_sec=.05)
        except Exception as exc:
            receive_error.append(str(exc))
            stop.set()

    def report(force=False):
        nonlocal next_report
        now = time.monotonic()
        if not force and now < next_report:
            return
        received,replaced,age = slot.counters()
        age_text = 'n/a' if age is None else f'{age:.3f}s'
        detail = f'{reason}; ROS callback age: {age_text}; replaced: {replaced}; rejects: {dict(rejected)}'
        atomic(folder/'camera_status.json',json.dumps(dict(publishers=node.count_publishers(cfg['camera_topic']) if node else 0,
               received=received,accepted=accepted,reason=detail,replaced=replaced,rejected=dict(rejected)),allow_nan=False).encode())
        next_report = now+1.

    for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):
        signal.signal(sig,interrupt)
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = Node('ballmate_funnel_'+folder.name)
        qos = QoSProfile(depth=1,history=HistoryPolicy.KEEP_LAST,reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(CompressedImage,cfg['camera_topic'],receive,qos)
        node.create_subscription(CameraInfo,'/camera_info',receive_info,qos)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        receiver = threading.Thread(target=spin,name='ros-camera-receiver',daemon=True)
        receiver.start()
        # Set brightness at startup so usb_cam cannot restore its default of 50.
        driver = subprocess.Popen(camera_driver_command(cfg),stdin=subprocess.DEVNULL,stdout=sys.stderr,stderr=sys.stderr)
        previous = None
        period = 1/cfg['preview_fps']
        next_frame = time.monotonic()
        report(True)
        while not stop.is_set() and os.getppid()==parent:
            if driver.poll() is not None:
                raise RuntimeError('usb_cam exited: '+str(driver.returncode))
            report()
            now = time.monotonic()
            if now < next_frame:
                stop.wait(min(.05,next_frame-now))
                continue
            # Bound all attempts, including invalid frames, to the preview rate.
            next_frame = now+period
            frame,info = slot.take()
            if frame is None:
                continue
            processed,error = process_frame(frame,info,previous,accepted+1,cfg)
            if error:
                rejected[error]+=1
                reason = error
                continue
            if stop.is_set() or os.getppid()!=parent:
                break
            previous,meta,jpeg = processed
            atomic(folder/'frame.bin',json.dumps(meta,allow_nan=False).encode()+b'\n'+jpeg)
            accepted+=1
            reason = f'Fresh JPEG accepted; callback age {meta["header_age_at_receipt"]:.3f}s'
        if receive_error:
            raise RuntimeError('ROS camera receiver: '+receive_error[0])
    except Exception as exc:
        reason = f'{type(exc).__name__}: {exc}'[:300]
        try: report(True)
        except Exception: pass
        raise
    finally:
        stop.set()
        if receiver is not None:
            receiver.join(timeout=1.)
        if driver is not None and driver.poll() is None:
            driver.send_signal(signal.SIGINT)
            try: driver.wait(timeout=3)
            except subprocess.TimeoutExpired:
                driver.terminate()
                try: driver.wait(timeout=1)
                except subprocess.TimeoutExpired: driver.kill(); driver.wait()
        if executor is not None:
            executor.shutdown(timeout_sec=1.)
        if node is not None: node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    run(json.loads(sys.argv[1]),sys.argv[2],int(sys.argv[3]))
