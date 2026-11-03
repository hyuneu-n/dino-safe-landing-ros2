#!/usr/bin/env python3
"""Capture native frames first, then render an unobstructed evidence video."""
import argparse
import bisect
import json
import math
import queue
import subprocess
import threading
import time
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from geometric_rollout_planner import motion_step


def consistent_plan(plan):
    if plan.get('algorithm')!='velocity_rollout':
        path=plan.get('selected_path_world',[])
        return len(path)==3 and np.allclose(path[1][:2],plan.get('execution_target_world',[]),atol=1e-5)
    n=int(plan['horizon']);curve=np.asarray(plan.get('selected_trajectory_world',[]))
    milestones=np.asarray(plan.get('selected_path_world',[]))
    if curve.shape!=(15*n+1,2) or milestones.shape!=(n+1,2):return False
    if not np.allclose(curve[::15],milestones,atol=1e-4):return False
    state=(*plan['position'][:2],math.radians(plan['yaw_deg']),plan['current_speed_mps'],plan['current_yaw_rate_rps'])
    next_state=motion_step(state,*plan['execution_velocity_command'],1/30)
    return bool(abs(plan['prediction_horizon_sec']-.5*n)<1e-6 and
                np.allclose(next_state[:2],plan['execution_target_world'],atol=.002,rtol=0))


def font(size):
    return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',size)


def render(frame, sample, fps, elapsed):
    canvas=Image.new('RGB',(1280,720),(10,17,25))
    # Image occupies its own rectangle: no HUD is drawn over any camera pixel.
    canvas.paste(frame.resize((960,600)),(0,64))
    d=ImageDraw.Draw(canvas)
    f,g=font(18),font(14)
    d.text((18,12),"METROPOLIS | DEPOT -> McDONALD'S",font=f,fill='white')
    d.text((18,37),'A* global route | geometric N-step rollout | actual Gazebo flight',font=g,fill='#a8bdcc')
    mission=sample.get('mission','WAITING').split()[0]
    odom=sample.get('odom') or (0,0,0)
    plan=sample.get('planning') or {}
    d.text((18,674),f'{elapsed:5.1f}s  {mission}  x {odom[0]:+.1f}  y {odom[1]:+.1f}  z {odom[2]:.2f} m',font=f,fill='#bcf4c6')
    d.text((978,16),'ACTUAL LOCAL PLAN',font=f,fill='white')
    d.text((978,44),f'N={plan.get("horizon",2)} | {plan.get("prediction_horizon_sec",1):.1f}s look-ahead',font=g,fill='#a8bdcc')
    origin=plan.get('position',odom)
    # Fixed 32m window, true world X/Y axes, centered on the planning origin.
    def point(p):return (1120+(p[0]-origin[0])*8,220-(p[1]-origin[1])*8)
    d.rectangle((970,76,1270,372),fill='#101f2b',outline='#335162')
    for offset in range(-16,17,4):
        d.line((1120+offset*8,76,1120+offset*8,372),fill='#263d4b')
        d.line((970,220+offset*8,1270,220+offset*8),fill='#263d4b')
    for segment in sample.get('candidates',[]):
        a,b,blocked=segment
        pa,pb=point(a),point(b)
        if all(970<=p[0]<=1270 and 76<=p[1]<=372 for p in (pa,pb)):
            d.line((pa,pb),fill='#713c42' if blocked else '#425768',width=1)
    trail=sample.get('trail',[])
    for a,b in zip(trail[:-1],trail[1:]):
        pa,pb=point(a),point(b)
        if all(970<=p[0]<=1270 and 76<=p[1]<=372 for p in (pa,pb)):
            d.line((pa,pb),fill='#5baeff',width=2)
    for obstacle in sample.get('obstacles',[]):
        x,y=point((obstacle['x'],obstacle['y']))
        r=obstacle['width']*4
        if 970+r<=x<=1270-r and 76+r<=y<=372-r:
            d.rectangle((x-r,y-r,x+r,y+r),fill='#ee5e47')
    path=plan.get('selected_trajectory_world') or plan.get('selected_path_world') or []
    split=15 if plan.get('algorithm')=='velocity_rollout' else 1
    for i,(a,b) in enumerate(zip(path[:-1],path[1:])):
        pa,pb=point(a),point(b)
        if i<split:d.line((pa,pb),fill='#f7d86b',width=5)
        else:
            for k in range(0,10,2):
                p=tuple(pa[j]+(pb[j]-pa[j])*k/10 for j in (0,1))
                q=tuple(pa[j]+(pb[j]-pa[j])*(k+1)/10 for j in (0,1))
                d.line((p,q),fill='#68efa2',width=4)
    for i,p in enumerate((plan.get('selected_path_world') or [])[1:]):
        px,py=point(p);d.ellipse((px-4,py-4,px+4,py+4),fill='#68efa2')
        d.text((px+6,py-10),str(i+1),font=g,fill='white')
    target=plan.get('execution_target_world')
    if target:
        px,py=point(target);d.ellipse((px-4,py-4,px+4,py+4),fill='#ff8edd')
    px,py=point(odom);d.ellipse((px-5,py-5,px+5,py+5),fill='#5baeff')
    labels=[('Yellow: first 0.5s forecast','#f7d86b'),('Green: remaining forecast','#68efa2'),
            ('Blue: actual odometry trail','#5baeff'),('Gray/red: sampled candidates','#b6bdc4'),
            ('Pink: next pose command','#ff8edd')]
    for i,(label,color) in enumerate(labels):d.text((978,388+i*24),label,font=g,fill=color)
    age=sample['wall']-sample.get('plan_wall',sample['wall'])
    d.text((978,522),f'Planner: {plan.get("status","WAITING")}',font=g,fill='white')
    d.text((978,546),f'Candidates: {plan.get("candidate_count",0)} | valid {plan.get("valid_count",0)}',font=g,fill='white')
    d.text((978,570),f'Replan {plan.get("replan_interval_s",.25):.2f}s | age {age:.2f}s',font=g,fill='white')
    d.text((978,594),f'Plan {plan.get("plan_ms",0):.1f}ms',font=g,fill='white')
    d.text((978,642),f'Source measured: {fps:.1f} fps',font=g,fill='#a8bdcc')
    d.text((978,666),'No interpolated flight frames',font=g,fill='#a8bdcc')
    if not mission.startswith('CRUISE') or plan.get('status')!='OK':
        d.rectangle((970,76,1270,372),fill='#101f2b',outline='#335162')
        d.text((988,190),'Local cruise planning inactive',font=g,fill='white')
        d.text((988,222),mission if not mission.startswith('CRUISE') else plan.get('status','WAITING'),font=f,fill='#68efa2')
    return canvas


def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True)
    p.add_argument('--timeout',type=float,default=260);p.add_argument('--fps',type=int,default=30)
    args=p.parse_args();args.out.parent.mkdir(parents=True,exist_ok=True)
    raw=args.out.parent/'native_frames';raw.mkdir(exist_ok=True)
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image as ROSImage
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.executors import ExternalShutdownException
    rclpy.init();node=rclpy.create_node('planner_evidence_recorder')
    state={'mission':'WAITING','planning':{},'odom':None,'trail':[],'candidates':[], 'obstacles':[]}
    frames=[];q=queue.Queue(maxsize=90);dropped=0;errors=[]
    def writer():
        while True:
            item=q.get()
            if item is None:q.task_done();break
            path,rgb=item
            try:Image.fromarray(rgb).save(path,'JPEG',quality=93)
            except Exception as e:errors.append(str(e))
            finally:q.task_done()
    worker=threading.Thread(target=writer);worker.start()
    def image(msg):
        nonlocal dropped
        if state['odom'] is None:return
        n=len(frames);path=raw/f'{n:06d}.jpg'
        channels=msg.step//msg.width
        a=np.frombuffer(bytes(msg.data),np.uint8).reshape(msg.height,msg.step)[:,:msg.width*channels].reshape(msg.height,msg.width,channels)[:,:,:3]
        if msg.encoding.lower().startswith('bgr'):a=a[:,:,::-1]
        sample={k:v for k,v in state.items()};sample.update(wall=time.monotonic(),stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,file=path.name)
        try:q.put_nowait((path,np.ascontiguousarray(a)))
        except queue.Full:dropped+=1;return
        frames.append(sample)
    def planning(msg):
        try:state['planning']=json.loads(msg.data);state['plan_wall']=time.monotonic()
        except ValueError:pass
    def odom(msg):
        x=msg.pose.pose.position;state['odom']=(x.x,x.y,x.z)
        state['trail']=(state['trail']+[(x.x,x.y)])[-120:]
    def candidates(msg):
        values=[]
        for m in msg.markers:
            if m.ns not in ('valid_candidates','blocked_candidates'):continue
            for a,b in zip(m.points[::2],m.points[1::2]):
                values.append(((a.x,a.y),(b.x,b.y),m.ns=='blocked_candidates'))
        state['candidates']=values[::3]
    node.create_subscription(ROSImage,'/demo/flight_view/image_raw',image,qos_profile_sensor_data)
    node.create_subscription(Odometry,'/drone/odom',odom,qos_profile_sensor_data)
    node.create_subscription(String,'/mission/status',lambda m:state.update(mission=m.data),10)
    node.create_subscription(String,'/planning/status',planning,10)
    node.create_subscription(MarkerArray,'/planning/candidates',candidates,2)
    # Obstacle metadata is for the explanatory diagram only, never a planner input.
    import urllib.request
    def spin():
        try:rclpy.spin(node)
        except ExternalShutdownException:pass
    spinner=threading.Thread(target=spin,daemon=True);spinner.start()
    start=time.monotonic();landed=None;last_print=start
    print('EVIDENCE_RECORDER_READY',flush=True)
    while time.monotonic()-start<args.timeout:
        now=time.monotonic()
        try:
            with urllib.request.urlopen('http://127.0.0.1:18082/api/state',timeout=.3) as response:
                state['obstacles']=json.load(response).get('obstacles',[])
        except Exception:pass
        if state['mission'].startswith('LANDED'):
            landed=landed or now
            if now-landed>=3:break
        if now-last_print>=10:
            print(f'capture {now-start:.1f}s frames={len(frames)} dropped={dropped} {state["mission"].split()[0]}',flush=True);last_print=now
        time.sleep(.2)
    rclpy.shutdown();spinner.join(timeout=3);q.join();q.put(None);worker.join()
    (args.out.parent/'frame_samples.json').write_text(json.dumps(frames))
    if errors or not frames:raise RuntimeError(errors or 'No camera frames')
    stamps=np.array([f['stamp'] for f in frames]);walls=np.array([f['wall'] for f in frames])
    fps=(len(frames)-1)/(walls[-1]-walls[0]);intervals=np.diff(stamps)
    valid=[f['planning'] for f in frames if f['planning'].get('status')=='OK' and f['mission'].startswith('CRUISE')]
    mismatch=sum(not consistent_plan(v) for v in valid)
    lengths=[np.linalg.norm(np.diff(np.asarray(v['selected_path_world'])[:,:2],axis=0),axis=1).tolist() for v in valid if len(v.get('selected_path_world',[]))==3]
    bad_lengths=sum(not np.allclose(np.linalg.norm(np.diff(np.asarray(v['selected_path_world'])[:,:2],axis=0),axis=1),[4,4],atol=1e-4) for v in valid if v.get('algorithm')!='velocity_rollout')
    metadata=dict(completed=landed is not None,native_frames=len(frames),native_wall_fps=fps,
                  native_stamp_fps=(len(frames)-1)/(stamps[-1]-stamps[0]),
                  frame_interval_p95_sec=float(np.percentile(intervals,95)),duplicate_sensor_stamps=int(sum(intervals==0)),
                  writer_dropped_frames=dropped,validated_plan_frames=len(valid),h2_first_target_mismatch_frames=mismatch,
                  h2_bad_step_length_frames=bad_lengths,
                  observation_only_camera=True,output_fps=args.fps,algorithm='A* + geometric velocity rollout',
                  rollout_evidence_mismatch_frames=mismatch,candidate_display_segment_stride=3)
    args.out.with_suffix('.json').write_text(json.dumps(metadata,indent=2))
    if landed is None or mismatch or bad_lengths:raise RuntimeError('Flight incomplete or plan evidence inconsistent')
    encoder=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r',str(args.fps),'-i','-','-an','-c:v','libx264','-preset','fast','-crf','19','-pix_fmt','yuv420p','-movflags','+faststart',str(args.out)],stdin=subprocess.PIPE)
    duration=walls[-1]-walls[0];last=-1;held=0
    for i in range(math.ceil(duration*args.fps)):
        t=walls[0]+i/args.fps;j=max(0,bisect.bisect_right(walls,t)-1)
        held+=j==last;last=j
        with Image.open(raw/frames[j]['file']) as image:
            canvas=render(image,frames[j],fps,t-walls[0]);encoder.stdin.write(canvas.tobytes())
    encoder.stdin.close()
    if encoder.wait()!=0:raise RuntimeError('Encoding failed')
    metadata.update(output_duration_sec=duration,held_output_frames=held)
    args.out.with_suffix('.json').write_text(json.dumps(metadata,indent=2))
    print(json.dumps(metadata),flush=True)


if __name__=='__main__':main()
