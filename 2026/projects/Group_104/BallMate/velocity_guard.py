"""Independent local velocity publisher; expires commands even if the planner freezes."""
import json
import math
import os
import select
import signal
import sys
import time


def main(cfg):
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import TwistStamped
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node=Node(cfg.get('guard_name','ballmate_velocity_guard'))
    pub=node.create_publisher(TwistStamped,cfg['cmd_topic'],1)
    stop=False; armed=False; last=0.; pending=b''; velocity=(0.,0.)
    def interrupt(*_):
        nonlocal stop
        stop=True
    for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):
        signal.signal(sig,interrupt)
    def publish(v,w):
        msg=TwistStamped(); msg.header.stamp=node.get_clock().now().to_msg()
        msg.twist.linear.x=float(v); msg.twist.angular.z=float(w)
        pub.publish(msg)
    try:
        while not stop:
            if select.select([sys.stdin.fileno()],[],[],cfg['control_interval']/2)[0]:
                data=os.read(sys.stdin.fileno(),4096)
                if not data: break
                pending+=data
                while b'\n' in pending:
                    raw,pending=pending.split(b'\n',1)
                    stamp,v,w=json.loads(raw)
                    now=time.monotonic()
                    if not all(math.isfinite(x) for x in (stamp,v,w)) or not 0<=now-stamp<=cfg['velocity_lease']:
                        stop=True; break
                    if not ((0<=v<=cfg['speed']) or (cfg.get('allow_reverse',False) and -cfg['reverse_speed']<=v<0 and w==0)) or abs(w)>cfg['turn_speed'] or (v==0 and w<0 and not cfg.get('allow_right_turn',False)):
                        stop=True; break
                    last=stamp; velocity=(v,w); armed=True
                if len(pending)>4096: break
            if stop: break
            if armed:
                if time.monotonic()-last>cfg['velocity_lease']:
                    break
                publish(*velocity)
    finally:
        # Also runs on pipe EOF, malformed commands and normal shutdown.
        deadline=time.monotonic()+cfg['stop_burst']
        while time.monotonic()<deadline:
            publish(0.,0.); time.sleep(cfg['control_interval']/2)
        node.destroy_node(); rclpy.try_shutdown()

if __name__=='__main__':
    main(json.loads(sys.argv[1]))
