"""Goal-local, fully observed horizontal-surface footprint checks.

Ground-demo assumptions: yaw-only downward camera, metre optical-axis depth,
surface z in [-.05,.5]. DINO texture is a preference, not a geometric veto.
"""
import math
import numpy as np
from landing_geometry import DOWN_CAMERA_Z_M,LANDING_ORIGIN_CLEARANCE_M
from landing_policy import goal_mask,pixel_from_world,safe_representatives,LANDING_GOAL_RADIUS_M

PLANE_HALF_TOLERANCE_M=.02  # max footprint height spread .04m < .10m foot gap
LOCK_CAMERA_RANGE_M=2.0  # vertical half-FOV .629*2m > 1m footprint
LOCK_MAX_AGE_SEC=8.0  # nominal remaining descent <4s; bounded static-scene memory


def erode_disk(mask,radius):
    if radius==0:return mask.copy()
    h,w=mask.shape
    if 2*radius+1>min(h,w):return np.zeros_like(mask)
    padded=np.pad(mask,radius,constant_values=False)
    out=np.ones_like(mask)
    cache={}
    from numpy.lib.stride_tricks import sliding_window_view
    for dy in range(-radius,radius+1):
        dx=int(math.floor(math.sqrt(radius*radius-dy*dy)))
        if dx not in cache:
            cache[dx]=sliding_window_view(padded,2*dx+1,axis=1).all(axis=-1)
        out &= cache[dx][radius+dy:radius+dy+h,radius-dx:radius-dx+w]
    return out


def surface_candidates(depth,pose,goal,fx,fy,footprint_m=1.,surface_range=(-.05,.5)):
    h,w=depth.shape
    valid=np.isfinite(depth)&(depth>=.1)&(depth<=400)
    if not valid.any():return []
    hint=float(np.median(depth[valid]))
    seeds=valid&goal_mask(depth.shape,pose,hint,goal,fx,fy)
    # Ground surfaces only; do not silently deliver onto store awnings/roofs.
    levels=np.unique(np.round(depth[seeds]/.02)*.02)
    candidates=[]
    for level in levels:
        surface_z=pose[2]+DOWN_CAMERA_Z_M-level
        if not surface_range[0]<=surface_z<=surface_range[1] or level<=PLANE_HALF_TOLERANCE_M:continue
        radius=math.ceil(footprint_m*max(fx,fy)/(level-PLANE_HALF_TOLERANCE_M))
        desired=pixel_from_world(goal,level,pose,fx,fy,w,h)
        goal_radius_px=math.ceil(LANDING_GOAL_RADIUS_M*max(fx,fy)/level)
        reach=radius+goal_radius_px+2
        u1=max(0,int(math.floor(desired[0]-reach)));u2=min(w,int(math.ceil(desired[0]+reach+1)))
        v1=max(0,int(math.floor(desired[1]-reach)));v2=min(h,int(math.ceil(desired[1]+reach+1)))
        if u2<=u1 or v2<=v1:continue
        region=valid[v1:v2,u1:u2]&(np.abs(depth[v1:v2,u1:u2]-level)<=PLANE_HALF_TOLERANCE_M)
        eligible=erode_disk(region,radius)
        eligible &= goal_mask(depth.shape,pose,level,goal,fx,fy)[v1:v2,u1:u2]
        for u,v,area in safe_representatives(eligible,(desired[0]-u1,desired[1]-v1)):
            candidates.append((u+u1,v+v1,area,float(depth[v+v1,u+u1])))
    return candidates


def certified_anchor(target,certificates,tolerance=1e-4):
    return next((point for point in certificates
                 if np.all(np.isfinite(target)) and np.linalg.norm(np.asarray(target)-point)<=tolerance),None)


def locked_surface_observed(depth,pose,target,fx,fy,footprint_m=1.,require_full=False,origin_clearance=LANDING_ORIGIN_CLEARANCE_M):
    """Verify the visible part of a previously full-footprint certified anchor.

    No new XY is invented below the full-footprint visibility range. This is
    bounded static-scene memory, NOT moving-obstacle safety outside current FOV.
    """
    surface=target[2]-origin_clearance
    distance=pose[2]+DOWN_CAMERA_Z_M-surface
    if distance<.1:return False
    h,w=depth.shape
    u,v=pixel_from_world(target[:2],distance,pose,fx,fy,w,h)
    if not 0<=u<w or not 0<=v<h:return False
    yy,xx=np.indices(depth.shape)
    radius=footprint_m*max(fx,fy)/distance
    if require_full and (u-radius<0 or v-radius<0 or u+radius>=w or v+radius>=h):return False
    selected=depth[(xx-u)**2+(yy-v)**2<=radius**2]
    return (len(selected)>=25 and np.all(np.isfinite(selected)&(selected>=.1)) and
            bool(np.all(np.abs(selected-distance)<=.04)))

