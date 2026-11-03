"""Multi-segment velocity-space rollouts, inspired by DWA.

Position/yaw kinematics only: command interpolation bounds are not a physical
force/wind model, and DWA's physical braking-admissibility theorem is NOT claimed.
"""
import math
import time
from itertools import product
from dataclasses import dataclass
import numpy as np
from local_path_planner import (build_local_costmap,_candidate_cost,PlanResult,FREE)

@dataclass(frozen=True)
class MotionConfig:
    segment_sec:float=.5
    sample_sec:float=1/30
    max_speed:float=8.
    speed_change:float=12.
    max_yaw_rate:float=math.radians(60)
    yaw_rate_change:float=math.radians(120)
    speed_targets:tuple=(0.,2.,4.,8.)
    yaw_targets:tuple=(-60.,-30.,0.,30.,60.)

def wrap(angle):return math.atan2(math.sin(angle),math.cos(angle))

def motion_step(state,speed_target,yaw_target,dt,cfg=MotionConfig()):
    x,y,yaw,v,w=state
    vn=v+float(np.clip(speed_target-v,-cfg.speed_change*dt,cfg.speed_change*dt))
    wn=w+float(np.clip(yaw_target-w,-cfg.yaw_rate_change*dt,cfg.yaw_rate_change*dt))
    vn=float(np.clip(vn,0,cfg.max_speed));wn=float(np.clip(wn,-cfg.max_yaw_rate,cfg.max_yaw_rate))
    middle=yaw+(w+wn)*dt/4
    distance=(v+vn)*dt/2
    return np.array([x+distance*math.cos(middle),y+distance*math.sin(middle),wrap(yaw+(w+wn)*dt/2),vn,wn])

def rollout(initial,speed_target,yaw_sequence,cfg=MotionConfig()):
    states=[np.asarray(initial,float)];ends=[states[0][:2]];turns=[]
    for target in yaw_sequence:
        total=0.
        n=round(cfg.segment_sec/cfg.sample_sec)
        for _ in range(n):
            before=states[-1];after=motion_step(before,speed_target,math.radians(target),cfg.segment_sec/n,cfg)
            total+=math.degrees(wrap(after[2]-before[2]));states.append(after)
        ends.append(states[-1][:2]);turns.append(total)
    return np.asarray(states),np.asarray(ends),tuple(turns)

def rollout_batch(initial,choices,horizon,cfg):
    state=np.tile(np.asarray(initial,float),(len(choices),1));states=[state]
    n=round(cfg.segment_sec/cfg.sample_sec);dt=cfg.segment_sec/n
    for segment in range(horizon):
        target=choices[:,segment+1]*math.pi/180
        for _ in range(n):
            x,y,yaw,v,w=state.T
            vn=np.clip(v+np.clip(choices[:,0]-v,-cfg.speed_change*dt,cfg.speed_change*dt),0,cfg.max_speed)
            wn=np.clip(w+np.clip(target-w,-cfg.yaw_rate_change*dt,cfg.yaw_rate_change*dt),-cfg.max_yaw_rate,cfg.max_yaw_rate)
            middle=yaw+(w+wn)*dt/4;distance=(v+vn)*dt/2
            yn=yaw+(w+wn)*dt/2
            state=np.column_stack((x+distance*np.cos(middle),y+distance*np.sin(middle),np.arctan2(np.sin(yn),np.cos(yn)),vn,wn))
            states.append(state)
    return np.stack(states,axis=1)

def plan_rollout(depth,goal,cfg,remembered=None,initial=(0.,0.,0.,0.,0.),motion=MotionConfig()):
    try:costmap=build_local_costmap(depth,cfg,remembered)
    except (ValueError,TypeError):return PlanResult('NO_SENSOR',None,[],None,'Invalid depth: hold')
    goal=np.asarray(goal,float)
    if goal.shape!=(2,) or not np.all(np.isfinite(goal)):return PlanResult('NO_GOAL',None,[],costmap,'Invalid goal')
    candidates=[]
    nominal=motion.max_speed*motion.segment_sec*cfg.horizon
    choices=np.asarray([(speed,*sequence) for speed in motion.speed_targets for sequence in product(motion.yaw_targets,repeat=cfg.horizon)])
    batch=rollout_batch(initial,choices,cfg.horizon,motion)
    n=round(motion.segment_sec/motion.sample_sec)
    for choice,states in zip(choices,batch):
            speed=choice[0];sequence=choice[1:]
            ends=states[::n,:2]
            yawdiff=np.diff(states[:,2]);yawdiff=np.arctan2(np.sin(yawdiff),np.cos(yawdiff))
            turns=tuple(np.degrees(yawdiff.reshape(cfg.horizon,n).sum(axis=1)))
            dense=np.empty((len(states)*2-1,2))
            dense[::2]=states[:,:2];dense[1::2]=(states[:-1,:2]+states[1:,:2])/2
            candidate=_candidate_cost(states[:,:2],turns,goal,costmap,cfg,samples_override=dense)
            candidate.points_xy=ends
            candidate.trajectory_xy=states[:,:2]
            candidate.motion_states=states
            candidate.command=(speed,math.radians(sequence[0]))
            # Progress against the same nominal horizon, not a zero-length path
            # (which must never make an idle candidate look perfectly successful).
            progress=np.linalg.norm(np.asarray(initial)[:2]-goal)-np.linalg.norm(states[-1,:2]-goal)
            candidate.goal_progress_m=float(progress)
            candidate.goal_cost=float(np.clip((nominal-progress)/(2*nominal),0,1))
            desired=math.atan2(goal[1]-states[-1,1],goal[0]-states[-1,0])
            alignment=abs(wrap(desired-states[-1,2]))/math.pi
            initial_bearing=math.atan2(goal[1]-initial[1],goal[0]-initial[0])
            initial_alignment=abs(wrap(initial_bearing-initial[2]))/math.pi
            candidate.turn_cost=sum(abs(t) for t in turns)/(60*motion.segment_sec*cfg.horizon)
            candidate.total_cost=(cfg.weight_goal*candidate.goal_cost+cfg.weight_clearance*candidate.clearance_cost+
                # For H1 a heading improvement costs at most .15/(30deg)
                # per degree; alignment weight must exceed .9/(180deg).
                # Weight 1.0 avoids rewarding permanent straight flight when
                # a waypoint is behind. This is a policy bound, not tuning proof.
                cfg.weight_turn*candidate.turn_cost+1.0*alignment+.10*(1-speed/motion.max_speed))
            if candidate.collision:candidate.total_cost=math.inf
            # An idle trajectory can have excellent obstacle clearance while
            # never reaching the goal. Require progress OR useful alignment;
            # retain safe in-place turning/braking, reject purposeless holds.
            if progress<=1e-3 and alignment>=initial_alignment-1e-3:
                candidate.total_cost=math.inf
            # Receding horizon executes only the first segment. Do not keep
            # postponing all improvement into segment2/3 with an idle prefix.
            prefix=states[n]
            prefix_progress=np.linalg.norm(np.asarray(initial)[:2]-goal)-np.linalg.norm(prefix[:2]-goal)
            prefix_bearing=math.atan2(goal[1]-prefix[1],goal[0]-prefix[0])
            prefix_alignment=abs(wrap(prefix_bearing-prefix[2]))/math.pi
            if prefix_progress<=1e-3 and prefix_alignment>=initial_alignment-1e-3:
                candidate.total_cost=math.inf
            candidates.append(candidate)
    valid=[c for c in candidates if math.isfinite(c.total_cost)]
    if not valid:return PlanResult('NO_PATH',None,candidates,costmap,'No observed collision-free goal-directed rollout')
    selected=min(valid,key=lambda c:(c.total_cost,c.turn_cost,-c.command[0]))
    return PlanResult('OK',selected,candidates,costmap,'Multi-segment geometric velocity rollout')

def timed_rollout(*args):
    start=time.perf_counter();result=plan_rollout(*args)
    return result,(time.perf_counter()-start)*1000

def execution_observed(costmap,world_points,reference):
    points=np.asarray(world_points)-np.asarray(reference[:2]);c,s=math.cos(reference[2]),math.sin(reference[2])
    local=np.column_stack((c*points[:,0]+s*points[:,1],-s*points[:,0]+c*points[:,1]))
    local=local[np.linalg.norm(local,axis=1)>=.3]
    return bool(np.all(costmap.states_at(local)==FREE))
