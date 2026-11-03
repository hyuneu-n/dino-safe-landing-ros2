#!/usr/bin/env python3
"""Controlled ROS-input corruption over actual camera data, not physical sensor faults."""
import argparse
import copy
import json
import math
from pathlib import Path
import time
import numpy as np


def main():
    import rclpy
    from sensor_msgs.msg import Image
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data
    ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);ap.add_argument('--down',action='store_true');args=ap.parse_args()
    rclpy.init();node=rclpy.create_node('controlled_depth_failure_relay')
    pub=node.create_publisher(Image,'/drone/down_depth_policy_test' if args.down else '/drone/front_depth_policy_test',10)
    state={'mission':'','started':None,'phase':None,'saved':None}
    rows=[];positions=[];plans=[]
    kinds=('down_inf',) if args.down else ('nan','zero','inf','partial_nan','partial_inf','replay')
    def status(msg):
        state['mission']=msg.data
        trigger='SCAN' if args.down else 'CRUISE'
        if state['started'] is None and msg.data.startswith(trigger):state['started']=time.monotonic()
    def odom(msg):
        p=msg.pose.pose.position
        positions.append([time.monotonic(),p.x,p.y,p.z])
    def plan(msg):
        try:plans.append([time.monotonic(),json.loads(msg.data)['status']])
        except (ValueError,KeyError):pass
    def relay(msg):
        now=time.monotonic();kind=None;index=None
        if state['started'] is not None:
            elapsed=now-state['started']
            if args.down:kind='down_inf'
            else:
                index=int(elapsed//4)
                if index<len(kinds) and elapsed-index*4<2:kind=kinds[index]
        if state['phase']!=kind:
            if rows and rows[-1]['end'] is None:rows[-1]['end']=now
            state['phase']=kind
            if kind is not None:
                rows.append({'kind':kind,'start':now,'end':None});state['saved']=copy.deepcopy(msg)
                print('FAULT '+kind,flush=True)
        result=msg
        if kind=='replay':result=state['saved']
        elif kind is not None:
            result=copy.deepcopy(msg)
            a=np.frombuffer(bytes(msg.data),np.float32).reshape(msg.height,msg.step//4).copy()
            if kind.startswith('partial_'):
                a[:,msg.width//2-30:msg.width//2+30]=np.nan if kind=='partial_nan' else np.inf
            else:a[:]=dict(nan=np.nan,zero=0.,inf=np.inf,down_inf=np.inf)[kind]
            result.data=a.tobytes()
        pub.publish(result)
    node.create_subscription(Image,'/drone/down_depth/depth/image_raw' if args.down else '/drone/front_depth/depth/image_raw',relay,qos_profile_sensor_data)
    node.create_subscription(Odometry,'/drone/odom',odom,qos_profile_sensor_data)
    node.create_subscription(String,'/mission/status',status,10)
    node.create_subscription(String,'/landing/status' if args.down else '/planning/status',plan,10)
    start=time.monotonic()
    while time.monotonic()-start<320:
        rclpy.spin_once(node,timeout_sec=.05)
        if state['mission'].startswith(('LANDED','ABORTED')):break
    for row in rows:
        settle=1.25 if row['kind']=='replay' else .35
        end=row['end'] if row['end'] is not None else time.monotonic()
        samples=[q[1:] for q in positions if row['start']+settle<=q[0]<=end-.15]
        displacement=max((math.dist(samples[0],q) for q in samples),default=None) if samples else None
        span=end-.15-(row['start']+settle)
        stops=sum(row['start']+settle<=t<=end-.15 and s=='NO_SENSOR' for t,s in plans)
        row.update(settle_sec=settle,measured_window_sec=span,odom_samples=len(samples),
                   maximum_displacement_m=displacement,no_sensor_plan_count=stops,
                   hold_verified=len(samples)>=5 and displacement is not None and displacement<=.03 and stops>=1)
    result=dict(passed=len(rows)==len(kinds) and all(r['hold_verified'] for r in rows) and
                       (not args.down or state['mission'].startswith('ABORTED')),faults=rows,
                final_mission=state['mission'],scope='Actual camera -> controlled relay -> real controller and Gazebo odom. Not physical hardware corruption.',
                replay_detection_budget_sec='0.8s source timeout + 0.25s replan; measure after 1.25s, not instant stop.')
    args.output.write_text(json.dumps(result,indent=2))
    print(json.dumps(result),flush=True)
    node.destroy_node();rclpy.shutdown()
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
