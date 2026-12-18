"""Known dashboard-authored scene obstacles, not camera-only reconstruction.

Global routing gets the known scene; local movement still requires fresh Depth.
"""
import math
import numpy as np

def validated_obstacles(values):
    if not isinstance(values,list) or len(values)>20:raise ValueError('Invalid scenario obstacle list')
    out=[]
    for value in values:
        keys=('x','y','width','depth','height','ground_z')
        item={k:value.get(k,value.get('width') if k=='depth' else 0. if k=='ground_z' else None) for k in keys}
        if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in item.values()):raise ValueError('Invalid scenario obstacle geometry')
        if min(item['width'],item['depth'],item['height'])<=0:raise ValueError('Invalid obstacle dimensions')
        out.append({**item,'name':str(value.get('name','')),'status':str(value.get('status','active'))})
    return out

def overlay_obstacles(grid,obstacles,altitude=22.,clearance=2.):
    from geometric_global_planner import Grid
    values=validated_obstacles(list(obstacles))
    blocked=grid.blocked.copy();yy,xx=np.indices(blocked.shape)
    xx=grid.origin[0]+xx*grid.resolution;yy=grid.origin[1]+yy*grid.resolution
    margin=clearance+grid.resolution*math.sqrt(2)/2
    for o in values:
        if o['ground_z']>altitude+.3 or o['ground_z']+o['height']<altitude-.3:continue
        blocked|=(abs(xx-o['x'])<=o['width']/2+margin)&(abs(yy-o['y'])<=o['depth']/2+margin)
    return Grid(blocked,grid.origin,grid.resolution)

class ProgressWatchdog:
    def __init__(self,timeout=8.,distance=1.):
        self.timeout=timeout;self.distance=distance;self.anchor=None;self.since=None
    def reset(self,now,position):
        self.anchor=tuple(position[:2]);self.since=now
    def stalled(self,now,position):
        if self.anchor is None or math.dist(self.anchor,position[:2])>=self.distance:
            self.reset(now,position);return False
        return now-self.since>=self.timeout
