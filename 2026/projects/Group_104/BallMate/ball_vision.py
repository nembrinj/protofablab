"""Green ball calibration and tracking, independent of the funnel detector."""
import math
import statistics


def number(value, lo, hi):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not lo <= value <= hi:
        raise ValueError(f'Expected a number between {lo} and {hi}.')
    return float(value)


def profile_slot(slot, cfg):
    if slot not in cfg['profile_slots']:
        raise ValueError('Unknown ball profile slot.')
    return slot


def validate_profile(p, cfg):
    if not isinstance(p, dict): raise ValueError('Calibrate the selected ball profile first.')
    profile_slot(p.get('slot'), cfg)
    number(p.get('distance'), *cfg['calibration_distance_limits'])
    number(p.get('radius'), cfg['min_radius'], cfg['max_radius'])
    number(p.get('x'),0,cfg['camera_width']-1); number(p.get('y'),0,cfg['camera_height']-1)
    number(p.get('samples'),1,1000)
    if p.get('width') != cfg['camera_width'] or p.get('height') != cfg['camera_height']:
        raise ValueError('Ball profile resolution differs from the camera.')
    for key in ('hsv_low','hsv_median','hsv_high'):
        a=p.get(key)
        if not isinstance(a,list) or len(a)!=3: raise ValueError('Invalid ball HSV profile.')
        number(a[0],0,179); number(a[1],0,255); number(a[2],0,255)
    if any(not p['hsv_low'][i]<=p['hsv_median'][i]<=p['hsv_high'][i] for i in range(3)):
        raise ValueError('Invalid ball HSV ordering.')
    return p


def detect_ball(image, cfg):
    import cv2
    import numpy as np
    bc=cfg['ball']; profile=cfg.get('ball_profile')
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    def candidates(relaxed=False, calibration_low=None):
        low=list(bc['green_low']); high=list(bc['green_high'])
        if profile is not None:
            hm=bc['fallback_hue_margin'] if relaxed else bc['hue_margin']
            sm=bc['fallback_sv_margin'] if relaxed else bc['sv_margin']
            vm=bc['fallback_min_value'] if relaxed else bc['tracking_min_value']
            # A newly learned low-saturation ball must remain detectable in tracking.
            saturation_floor=max(bc['calibration_min_saturation'],min(low[1],int(profile['hsv_low'][1])))
            low=[max(low[0],int(profile['hsv_low'][0]-hm)),
                 max(saturation_floor,int(profile['hsv_low'][1]-sm)),
                 max(vm,int(profile['hsv_low'][2]-sm))]
            high=[min(high[0],int(math.ceil(profile['hsv_high'][0]+hm))),255,255]
        if calibration_low is not None:
            low[1],low[2]=calibration_low
        mask=cv2.inRange(hsv,tuple(low),tuple(high))
        kernel=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(3,3))
        mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,kernel)
        mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,kernel)
        contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        h,w=image.shape[:2]; choices=[]
        for c in contours:
            a=cv2.contourArea(c); per=cv2.arcLength(c,True)
            (x,y),r=cv2.minEnclosingCircle(c)
            if not bc['min_radius']<=r<=bc['max_radius'] or per<=0 or r<=0: continue
            if x-r<=0 or y-r<=0 or x+r>=w-1 or y+r>=h-1: continue
            circ=4*math.pi*a/per**2; fill=a/(math.pi*r*r)
            if circ< (bc['fallback_circularity'] if relaxed else bc['min_circularity']) or fill< (bc['fallback_fill'] if relaxed else bc['min_fill']): continue
            if profile is not None or calibration_low is not None:
                _,(rw,rh),_=cv2.minAreaRect(c)
                if max(rw,rh)<=0 or min(rw,rh)/max(rw,rh)<(bc['fallback_aspect'] if relaxed else bc['tracking_aspect']): continue
            if profile is None and abs(x-w/2)>w*bc['calibration_center_fraction']: continue
            choices.append((a*circ,c,x,y,r,a,circ,fill))
        choices.sort(key=lambda t:t[0],reverse=True)
        return mask,choices
    def ambiguous(items):
        return len(items)>1 and items[1][0]>=items[0][0]*bc['ambiguity_ratio']

    mask,choices=candidates()
    relaxed=False
    if profile is None:
        # Try bounded shadow filters only during calibration. Prefer a complete circle.
        if ambiguous(choices): return None
        best=choices[0] if choices else None
        if best is None or best[6]<.80 or best[7]<.85:
            for bounds in ((bc['green_low'][1],bc['tracking_min_value']),
                           (bc['calibration_min_saturation'],bc['fallback_min_value'])):
                trial_mask,trial=candidates(True,bounds)
                if not trial or ambiguous(trial): continue
                item=trial[0]
                if best is not None:
                    # Never switch to another object merely because it is larger.
                    if math.hypot(item[2]-best[2],item[3]-best[3])>max(best[4],item[4])*.5: continue
                    if item[0]*item[7]<=best[0]*best[7]: continue
                mask,choices,best,relaxed=trial_mask,trial,item,True
                if best[6]>=.80 and best[7]>=.85: break
    elif not choices:
        mask,choices=candidates(True); relaxed=True
    if not choices or ambiguous(choices): return None
    _,c,x,y,r,a,circ,fill=choices[0]
    bx,by,bw,bh=cv2.boundingRect(c)
    region=np.zeros((bh,bw),np.uint8)
    cv2.drawContours(region,[c],-1,255,-1,offset=(-bx,-by))
    # Measure pixels within the detected green region, not surrounding background.
    pixels=hsv[by:by+bh,bx:bx+bw][(region & mask[by:by+bh,bx:bx+bw])!=0]
    if len(pixels)<10: return None
    q=np.percentile(pixels,[5,50,95],axis=0)
    return dict(x=float(x),y=float(y),radius=float(r),diameter=float(2*r),area=float(a),
                circularity=float(circ),fill=float(fill),pixel_count=int(len(pixels)),
                hsv_low=q[0].tolist(),hsv_median=q[1].tolist(),hsv_high=q[2].tolist(),
                ellipse=None, relaxed=relaxed)


def summarize_ball(samples, cfg, slot, distance_m):
    if len(samples)<cfg['calibration_frames']: return None
    detections=[s['detection'] for s in samples]
    if any(d is None for d in detections): return None
    median=lambda k:statistics.median(d[k] for d in detections)
    x,y,r=median('x'),median('y'),median('radius')
    if max(math.hypot(d['x']-x,d['y']-y) for d in detections)>cfg['center_spread']: return None
    if max(abs(d['radius']-r) for d in detections)>r*cfg['radius_fraction']: return None
    result=dict(slot=slot,distance=distance_m,width=samples[-1]['width'],height=samples[-1]['height'],
                x=x,y=y,radius=r,diameter=2*r,area=median('area'),pixel_count=median('pixel_count'),
                circularity=median('circularity'),fill=median('fill'),samples=len(samples))
    # Preserve recurring shadow/light variation, not a single frame's extremes.
    for key,q in (('hsv_low',.10),('hsv_median',.50),('hsv_high',.90)):
        if key=='hsv_median':
            result[key]=[statistics.median(d[key][i] for d in detections) for i in range(3)]
        else:
            index=math.floor(q*(len(detections)-1)) if q<.5 else math.ceil(q*(len(detections)-1))
            result[key]=[sorted(d[key][i] for d in detections)[index] for i in range(3)]
    return result


class BallPresence:
    """A disappearance is a candidate event, never proof of a kick."""
    def __init__(self,cfg):
        self.cfg=cfg; self.seen=0; self.last_seen=None; self.armed=False; self.lost=False
        self.last_seq=None; self.last_frame_at=None; self.missing=0

    def update(self,meta):
        seq=meta['seq']; t=meta['received']
        if self.last_seq is not None and seq<=self.last_seq: return
        # Do not turn a missing video interval into a ball-loss event.
        if self.last_frame_at is not None and t-self.last_frame_at>self.cfg['camera_timeout']:
            self.seen=0; self.armed=False; self.lost=False; self.last_seen=None; self.missing=0
        self.last_seq=seq; self.last_frame_at=t
        if meta['detection'] is not None:
            self.seen+=1; self.last_seen=t; self.missing=0; self.lost=False
            if self.seen>=self.cfg['visible_frames']: self.armed=True; self.lost=False
        else:
            self.seen=0; self.missing+=1
            if self.missing>=self.cfg['missing_frames'] and self.armed and self.last_seen is not None and t-self.last_seen>=self.cfg['lost_seconds']:
                self.lost=True
