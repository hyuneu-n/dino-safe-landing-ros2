#!/usr/bin/env python3
"""Inject through dashboard API; measure depth, replanning and actual flight."""
import argparse
import json
import math
import sys
import time
import urllib.request
import urllib.error
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'dashboard'))
from obstacles import obstacle_sdf
from trajectory_clearance import audit_trajectory, sample_trajectory, _signed_surface_distance


def request(base, path, body=None):
    req = urllib.request.Request(base + path, data=None if body is None else json.dumps(body).encode(),
                                 headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return r.status, json.load(r)
    except urllib.error.HTTPError as exc:
        return exc.code, json.load(exc)


def main():
    import rclpy
    from sensor_msgs.msg import Image
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data
    p = argparse.ArgumentParser()
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--base', default='http://127.0.0.1:18081')
    p.add_argument('--timeout', type=float, default=200)
    p.add_argument('--world', type=Path, default=Path(__file__).resolve().parents[1]/'worlds/residential_delivery.world')
    p.add_argument('--target-x', type=float, default=150)
    p.add_argument('--target-y', type=float, default=0)
    p.add_argument('--obstacle-ahead', type=float, default=22)
    p.add_argument('--obstacle-lateral', type=float, default=0)
    p.add_argument('--arrival-tolerance', type=float, default=10)
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('dynamic_obstacle_evidence')
    data = dict(odom=None, mission='', positions=[], plans=[], depths=[],orientations=[],commands=[])
    def odom(msg):
        q = msg.pose.pose.position
        data['odom'] = [q.x, q.y, q.z]
        data['positions'].append([time.monotonic(), q.x, q.y, q.z])
        r=msg.pose.pose.orientation
        yaw=math.atan2(2*(r.w*r.z+r.x*r.y),1-2*(r.y*r.y+r.z*r.z))
        data['orientations'].append([time.monotonic(),yaw,data['mission']])
    def depth(msg):
        if msg.encoding == '32FC1':
            a = np.frombuffer(bytes(msg.data), np.float32).reshape(msg.height, msg.step//4)[:, :msg.width]
            a = a[msg.height//3:2*msg.height//3, msg.width//2-12:msg.width//2+12]
            a = a[np.isfinite(a) & (a > .4)]
            data['depths'].append([time.monotonic(), float(np.percentile(a, 5)) if len(a) else None])
    def plan(msg):
        try: data['plans'].append([time.monotonic(), json.loads(msg.data)])
        except ValueError: pass
    node.create_subscription(Odometry, '/drone/odom', odom, qos_profile_sensor_data)
    def command(msg):
        p=msg.pose.position;q=msg.pose.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        data['commands'].append([time.monotonic(),p.x,p.y,p.z,yaw,data['mission'],msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9])
    node.create_subscription(PoseStamped,'/mission/setpoint',command,10)
    node.create_subscription(Image, '/drone/front_depth/depth/image_raw', depth, qos_profile_sensor_data)
    node.create_subscription(String, '/planning/status', plan, 10)
    node.create_subscription(String, '/mission/status', lambda m:data.update(mission=m.data), 10)
    start = time.monotonic()
    placed = None
    spawn_time = None
    near_rejected = False
    while time.monotonic()-start < args.timeout:
        rclpy.spin_once(node, timeout_sec=.05)
        if placed is None and data['mission'].startswith('CRUISE') and data['odom']:
            pos = data['odom']
            code, _ = request(args.base, '/api/obstacles', {'x':pos[0], 'y':pos[1]})
            near_rejected = code == 400
            # Keep the event safely ahead of the initial straight corridor segment.
            code, result = request(args.base, '/api/obstacles',
                                   {'x':pos[0]+args.obstacle_ahead, 'y':pos[1]+args.obstacle_lateral})
            if code != 200: raise RuntimeError(result)
            placed = result['obstacle']
            spawn_time = time.monotonic()
            print('SPAWNED ' + json.dumps(placed), flush=True)
        if data['mission'].startswith(('LANDED','ABORTED')):
            break
    if placed is None: raise RuntimeError('no obstacle injection during CRUISE')
    after = [v for t,v in data['depths'] if spawn_time < t < spawn_time+3 and v is not None]
    before = [v for t,v in data['depths'] if spawn_time-3 < t < spawn_time and v is not None]
    turns = [p for t,p in data['plans'] if t > spawn_time and p.get('status') == 'OK' and
             any(abs(v)>0 for v in p.get('selected_steering_deg') or [])]
    world = args.world
    tree = ET.parse(world)
    tree.getroot().find('world').append(ET.fromstring(obstacle_sdf(placed['name'],placed['x'],placed['y'])).find('model'))
    audit_world = args.out/'audit_world.world'
    tree.write(audit_world)
    cruise_positions = [v[1:] for v in data['positions'] if v[3] >=21.5]
    audit = audit_trajectory(cruise_positions, audit_world)
    # Check the newly inserted tower for the entire flight after insertion,
    # including descent; it spans all occupied flight altitudes in this scenario.
    samples = sample_trajectory([v[1:] for v in data['positions'] if v[0]>=spawn_time])
    o = dict(name=placed['name'],kind='box',x=placed['x'],y=placed['y'],yaw=0,sx=3,sy=3)
    distances = [_signed_surface_distance(q,o) for q in samples]
    dynamic_clearance = min(distances) if distances else None
    dynamic_collision = sum(d<.45 for d in distances)
    code, cleared = request(args.base,'/api/obstacles/clear',{})
    _, state = request(args.base,'/api/state')
    pos = data['odom']
    goal_distance = math.hypot(pos[0]-args.target_x,pos[1]-args.target_y)
    depth_seen = any(0.5 < v < 24 for v in after)
    passed = (data['mission'].startswith('LANDED') and goal_distance<=args.arrival_tolerance and near_rejected and
              depth_seen and len(turns)>0 and audit.get('collision_free',False) and
              dynamic_collision==0 and code==200 and not state['obstacles'])
    result = dict(passed=passed,world=str(world.resolve()),goal=[args.target_x,args.target_y],elapsed_sec=time.monotonic()-start,final_mission=data['mission'],
                  arrival_tolerance_m=args.arrival_tolerance,
                  final_position=pos,goal_distance_m=goal_distance,placed=placed,
                  nearby_placement_rejected=near_rejected,depth_before_m=before[-5:],
                  depth_after_m=after[:10],depth_obstacle_seen=depth_seen,
                  turning_plans_after_spawn=len(turns),cruise_trajectory_audit=audit,
                  dynamic_obstacle_surface_clearance_m=dynamic_clearance,
                  dynamic_obstacle_collision_samples=dynamic_collision,clear_result=cleared,
                  limitation='Cruise audit covers explicit SDF box/cylinder geometry; included meshes and landing-surface safety are not fully audited.')
    (args.out/'flight_check.json').write_text(json.dumps(result,indent=2))
    (args.out/'flight_samples.json').write_text(json.dumps(data))
    print(json.dumps(result,ensure_ascii=False),flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if passed else 1


if __name__=='__main__':
    sys.exit(main())
