"""Short-lived GPIO servo operation. EOF/expired lease detaches PWM."""
import json
import math
import os
import select
import signal
import sys
import time


def angles(start, end, step):
    if not all(math.isfinite(v) for v in (start,end,step)) or step <= 0:
        raise ValueError('Invalid servo ramp')
    count=math.ceil(abs(end-start)/step)
    return [start]+[start+math.copysign(min(i*step,abs(end-start)),end-start) for i in range(1,count+1)]


def run(cfg):
    from gpiozero import AngularServo
    from gpiozero.pins.lgpio import LGPIOFactory
    if not cfg['servo_min'] <= cfg['servo_closed'] <= cfg['servo_max'] or not cfg['servo_min'] <= cfg['servo_open'] <= cfg['servo_max']:
        raise ValueError('Servo endpoints outside limits')
    stopped=False
    def stop(*_):
        nonlocal stopped
        stopped=True
    for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP): signal.signal(sig,stop)
    factory=LGPIOFactory()
    servo=None
    try:
        servo=AngularServo(cfg['servo_pin'],min_angle=cfg['servo_min'],max_angle=cfg['servo_max'],
            min_pulse_width=cfg['servo_min_pulse'],max_pulse_width=cfg['servo_max_pulse'],
            frame_width=cfg['servo_frame'],pin_factory=factory,initial_angle=None)
        ramp=angles(cfg['servo_closed'],cfg['servo_open'],cfg['servo_step'])
        print(f'HS-81 command: {ramp[0]:g} -> {ramp[-1]:g} deg; {len(ramp)} setpoints; interval {cfg["servo_interval"]:g}s; settle {cfg["servo_settle"]:g}s',file=sys.stderr,flush=True)
        index=0; last=0.; next_step=0.; settle_until=None; buf=b''
        progress_mode=cfg.get('servo_progress_ramp',False); fraction=0.
        started=time.monotonic()
        while not stopped:
            if select.select([sys.stdin.fileno()],[],[],0.02)[0]:
                data=os.read(sys.stdin.fileno(),4096)
                if not data: return 2
                buf+=data
                while b'\n' in buf:
                    line,buf=buf.split(b'\n',1)
                    fields=line.split(); now=time.monotonic()
                    if len(fields)!=(2 if progress_mode else 1): return 2
                    stamp=float(fields[0])
                    if not math.isfinite(stamp) or stamp>now: return 2
                    if progress_mode:
                        f=float(fields[1])
                        if not math.isfinite(f) or not 0<=f<=1: return 2
                    if now-stamp<=cfg['servo_lease'] and stamp>=last:
                        last=stamp
                        if progress_mode: fraction=max(fraction,f)
                if len(buf)>4096: return 2
            now=time.monotonic()
            if not last:
                if now-started>cfg['servo_lease']: return 2
                continue
            if now-last>cfg['servo_lease']: return 2
            # Docking advances the ramp only as measured wheel travel advances.
            allowed=(not progress_mode or index<=fraction*(len(ramp)-1)+1e-9)
            if index<len(ramp) and now>=next_step and allowed:
                servo.angle=ramp[index]; index+=1; next_step=now+cfg['servo_interval']
                if index==len(ramp): settle_until=now+cfg['servo_settle']
            elif settle_until is not None and now>=settle_until:
                print(f'HS-81 command complete: {ramp[-1]:g} deg; {index}/{len(ramp)} setpoints issued (no mechanical feedback).',file=sys.stderr,flush=True)
                return 0
        return 2
    finally:
        if servo is not None:
            servo.detach(); servo.close()
        factory.close()


if __name__=='__main__':
    sys.exit(run(json.loads(sys.argv[1])))
