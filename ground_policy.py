"""Ground-only map selection. Static-map exclusion, not a landing certificate."""
from pathlib import Path
import math
import numpy as np


def point_segment_distance(p,a,b):
    p,a,b=np.asarray(p,float),np.asarray(a,float),np.asarray(b,float)
    delta=b-a;d=float(delta@delta)
    return float(np.linalg.norm(p-(a+np.clip(float((p-a)@delta)/d,0,1)*delta))) if d else float(np.linalg.norm(p-a))


def near_polygon(p,polygon,radius):
    inside=False
    for a,b in zip(polygon,polygon[1:]+polygon[:1]):
        if point_segment_distance(p,a,b)<=radius:return True
        if (a[1]>p[1])!=(b[1]>p[1]) and p[0]<(b[0]-a[0])*(p[1]-a[1])/(b[1]-a[1])+a[0]:inside=not inside
    return inside


class GroundPolicy:
    def __init__(self,terrain,obstacles,bounds,other_triangles=None):
        self.terrain=np.asarray(terrain,float).reshape(-1,3,3)
        self.obstacles=obstacles;self.bounds=list(bounds)
        self.other=np.asarray(other_triangles if other_triangles is not None else [],float).reshape(-1,3,3)
        self.lo=self.other[:,:,:2].min(axis=1) if len(self.other) else np.empty((0,2))
        self.hi=self.other[:,:,:2].max(axis=1) if len(self.other) else np.empty((0,2))

    @classmethod
    def from_world(cls,world,city=None):
        from eval.audit_mesh_flight import load_meshes
        from dashboard.city_map import build_city_map
        import json
        world=Path(world)
        if city is None:city=build_city_map(world,json.loads(world.with_suffix('.waypoints.json').read_text()))
        meshes,errors,_,_=load_meshes(world)
        if errors:raise ValueError('지원하지 않는 지도 형상이 있습니다')
        ground=[m['triangles'] for m in meshes if m['name']=='regional_terrain']
        if not ground:raise ValueError('지면 형상을 확인할 수 없습니다')
        other=[m['triangles'] for m in meshes if m['name']!='regional_terrain']
        obstacles=[f for f in city['features'] if f['kind']!='mesh_convex_footprint']
        return cls(np.concatenate(ground),obstacles,city['mission_bounds'],np.concatenate(other) if other else None)

    def height(self,x,y):
        t=self.terrain
        if not len(t):raise ValueError('지면이 확인되지 않은 위치입니다')
        # Bounding filter keeps each click independent of the size of the full world.
        mask=(t[:,:,0].min(axis=1)<=x+1e-6)&(t[:,:,0].max(axis=1)>=x-1e-6)&(t[:,:,1].min(axis=1)<=y+1e-6)&(t[:,:,1].max(axis=1)>=y-1e-6)
        t=t[mask];a,b,c=t[:,0],t[:,1],t[:,2]
        den=(b[:,1]-c[:,1])*(a[:,0]-c[:,0])+(c[:,0]-b[:,0])*(a[:,1]-c[:,1])
        valid=abs(den)>1e-9;safe=np.where(valid,den,1.)
        u=((b[:,1]-c[:,1])*(x-c[:,0])+(c[:,0]-b[:,0])*(y-c[:,1]))/safe
        v=((c[:,1]-a[:,1])*(x-c[:,0])+(a[:,0]-c[:,0])*(y-c[:,1]))/safe
        w=1-u-v;valid&=(u>=-1e-6)&(v>=-1e-6)&(w>=-1e-6)
        if not valid.any():raise ValueError('지면이 확인되지 않은 위치입니다')
        return float(np.max((u*a[:,2]+v*b[:,2]+w*c[:,2])[valid]))

    def validate(self,x,y,radius=2.5,extra=()):
        if any(isinstance(v,(bool,np.bool_)) or not isinstance(v,(int,float,np.number)) or not math.isfinite(float(v)) for v in (x,y,radius)) or radius<=0:raise ValueError('올바른 지도 좌표가 필요합니다')
        x,y,radius=map(float,(x,y,radius));b=self.bounds
        if not b[0]+radius<=x<=b[2]-radius or not b[1]+radius<=y<=b[3]-radius:raise ValueError('지원되는 비행 구역 밖입니다')
        z=self.height(x,y)
        if not -.1<=z<=12.5:raise ValueError('현재 비행 설정으로 지원하지 않는 지면 높이입니다')
        levels=[self.height(x+radius*math.cos(a),y+radius*math.sin(a)) for a in np.linspace(0,2*math.pi,8,endpoint=False)]
        if max([z]+levels)-min([z]+levels)>.12:raise ValueError('경사나 단차가 있어 착륙 지면으로 선택할 수 없습니다')
        for f in self.obstacles:
            if f['z_max']>z+.35 and near_polygon((x,y),f['polygon'],radius):raise ValueError('건물 또는 장애물 주변은 목적지로 선택할 수 없습니다')
        if len(self.other):
            close=(self.lo[:,0]<=x+radius)&(self.hi[:,0]>=x-radius)&(self.lo[:,1]<=y+radius)&(self.hi[:,1]>=y-radius)&(self.other[:,:,2].max(axis=1)>z+.35)
            for t in self.other[close]:
                if near_polygon((x,y),t[:,:2].tolist(),radius):raise ValueError('건물·구조물 위에는 착륙할 수 없습니다')
        for o in extra:
            w=o.get('width',3)/2;d=o.get('depth',o.get('width',3))/2
            poly=[[o['x']-w,o['y']-d],[o['x']+w,o['y']-d],[o['x']+w,o['y']+d],[o['x']-w,o['y']+d]]
            if near_polygon((x,y),poly,radius):raise ValueError('추가한 장애물과 너무 가깝습니다')
        return dict(x=x,y=y,z=round(z,3),label='지도에서 선택한 지상 목적지',ground_only=True)
