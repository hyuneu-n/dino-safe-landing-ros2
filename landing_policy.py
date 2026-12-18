"""ROS-independent goal-bounded, observed-pixel landing policy."""
import math
import os
import numpy as np

LANDING_GOAL_RADIUS_M = float(os.environ.get('LANDING_GOAL_RADIUS_M','1.5'))
if not math.isfinite(LANDING_GOAL_RADIUS_M) or not 0 < LANDING_GOAL_RADIUS_M <= 10:
    raise ValueError('LANDING_GOAL_RADIUS_M must be in (0,10]')
# Legacy tests use 1.5m. Area-delivery demo explicitly uses 6m; sensor checks unchanged.
LANDING_OBSERVATION_TIMEOUT_SEC = 2.0  # detector period .5s + processing/transport budget
LANDING_HOLD_TIMEOUT_SEC = 30.0


def target_allowed(target, goal, radius=LANDING_GOAL_RADIUS_M):
    return (len(target)>=3 and all(math.isfinite(float(v)) for v in target[:3]) and
            math.hypot(target[0]-goal[0],target[1]-goal[1])<=radius)


def observed_target_medoid(targets):
    """Return an actual observed safe target, not an invented centroid/median."""
    points=np.asarray(targets,float)
    median=np.median(points,axis=0)
    return tuple(points[int(np.argmin(np.sum((points-median)**2,axis=1)))])


def fresh(now,last,max_age=LANDING_OBSERVATION_TIMEOUT_SEC):
    return last is not None and 0<=now-last<=max_age


def goal_mask(shape,pose,distance,goal,fx,fy,radius=LANDING_GOAL_RADIUS_M):
    h,w=shape
    yy,xx=np.indices(shape)
    yaw=pose[3] if len(pose)>3 else 0.
    c,s=math.cos(yaw),math.sin(yaw)
    forward=(h/2-yy)/fy*distance
    left=(w/2-xx)/fx*distance
    wx=pose[0]+c*forward-s*left
    wy=pose[1]+s*forward+c*left
    return (wx-goal[0])**2+(wy-goal[1])**2<=radius**2


def world_from_pixel(u,v,distance,pose,fx,fy,width=640,height=480):
    forward=(height/2-v)/fy*distance
    left=(width/2-u)/fx*distance
    yaw=pose[3] if len(pose)>3 else 0.
    c,s=math.cos(yaw),math.sin(yaw)
    return pose[0]+c*forward-s*left,pose[1]+s*forward+c*left


def pixel_from_world(goal,distance,pose,fx,fy,width=640,height=480):
    dx,dy=goal[0]-pose[0],goal[1]-pose[1]
    yaw=pose[3] if len(pose)>3 else 0.
    c,s=math.cos(yaw),math.sin(yaw)
    return width/2-(-s*dx+c*dy)*fx/distance,height/2-(c*dx+s*dy)*fy/distance


def safe_representatives(mask,desired_pixel):
    """Connected regions with representative pixels that really belong to mask."""
    from collections import deque
    h,w=mask.shape
    seen=np.zeros(mask.shape,bool)
    out=[]
    for y,x in zip(*np.where(mask)):
        if seen[y,x]:continue
        queue=deque([(int(y),int(x))]);seen[y,x]=True
        best=(int(y),int(x));best_distance=math.inf;area=0
        while queue:
            cy,cx=queue.popleft();area+=1
            distance=(cx-desired_pixel[0])**2+(cy-desired_pixel[1])**2
            if distance<best_distance:best_distance=distance;best=(cy,cx)
            for dy,dx in ((-1,0),(1,0),(0,-1),(0,1)):
                ny,nx=cy+dy,cx+dx
                if 0<=ny<h and 0<=nx<w and mask[ny,nx] and not seen[ny,nx]:
                    seen[ny,nx]=True;queue.append((ny,nx))
        out.append((best[1],best[0],area))
    return out

