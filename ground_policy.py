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
    def __init__(self,terrain,obstacles,bounds,other_triangles=None,ground_visuals=None):
        self.terrain=np.asarray(terrain,float).reshape(-1,3,3)
        self.obstacles=obstacles;self.bounds=list(bounds)
        self.ground_visuals=np.asarray(ground_visuals if ground_visuals is not None else [],float).reshape(-1,3,3)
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
        # These named street assets contain thin rendered paving above the terrain.
        # Read only low ground overlays; buildings are not eligible ground assets.
        import xml.etree.ElementTree as ET
        from eval.audit_mesh_flight import mesh_triangles
        visual_ground=[]
        for model in ET.parse(world).findall('.//world/model'):
            if model.get('name') not in {'downtown_streets','freight_streets_yards','town_gardens_streets'}:continue
            for link in model.findall('link'):
                for visual in link.findall('visual'):
                    uri=visual.findtext('geometry/mesh/uri')
                    if not uri:continue
                    # Frozen world assets use identity model/link/visual transforms.
                    for element in (model,link,visual):
                        pose=[float(v) for v in (element.findtext('pose') or '0 0 0 0 0 0').split()]
                        if any(abs(v)>1e-9 for v in pose):raise ValueError('포장면 좌표 변환을 확인해야 합니다')
                    visual_ground.append(mesh_triangles(Path(uri.removeprefix('file://'))))
        return cls(np.concatenate(ground),obstacles,[float(np.concatenate(ground)[:,:,0].min()),float(np.concatenate(ground)[:,:,1].min()),float(np.concatenate(ground)[:,:,0].max()),float(np.concatenate(ground)[:,:,1].max())],np.concatenate(other) if other else None, np.concatenate(visual_ground) if visual_ground else None)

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
        z=float(np.max((u*a[:,2]+v*b[:,2]+w*c[:,2])[valid]))
        # Surface height follows actual rendered paving without admitting roofs.
        if len(self.ground_visuals):
            overlays=self.ground_visuals
            close=(overlays[:,:,0].min(axis=1)<=x)&(overlays[:,:,0].max(axis=1)>=x)&(overlays[:,:,1].min(axis=1)<=y)&(overlays[:,:,1].max(axis=1)>=y)&(overlays[:,:,2].min(axis=1)>=z-.02)&(overlays[:,:,2].max(axis=1)<=z+.30)
            if close.any():
                try:z=max(z,GroundPolicy(overlays[close],[],self.bounds).height(x,y))
                except ValueError:pass
        return z

    def validate(self,x,y,radius=2.5,extra=()):
        if any(isinstance(v,(bool,np.bool_)) or not isinstance(v,(int,float,np.number)) or not math.isfinite(float(v)) for v in (x,y,radius)) or radius<=0:raise ValueError('올바른 지도 좌표가 필요합니다')
        x,y,radius=map(float,(x,y,radius));b=self.bounds
        if not b[0]+radius<=x<=b[2]-radius or not b[1]+radius<=y<=b[3]-radius:raise ValueError('실제 지면 지도 밖입니다')
        z=self.height(x,y)
        if not -.1<=z<=12.5:raise ValueError('지면이 너무 높아 현재 순항 높이에서 접근할 수 없습니다')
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


    def resolve(self,x,y,radius=2.5,extra=(),search_m=20.):
        """Resolve a requested area to a nearby ground approach; not sensor certification."""
        if any(isinstance(v,(bool,np.bool_)) or not isinstance(v,(int,float,np.number)) or not math.isfinite(float(v)) for v in (x,y)):
            raise ValueError('올바른 지도 좌표가 필요합니다')
        x,y=float(x),float(y)
        # A point beyond the real terrain is never silently moved into the map.
        if not self.bounds[0]<=x<=self.bounds[2] or not self.bounds[1]<=y<=self.bounds[3]:
            raise ValueError('실제 지면 지도 밖입니다')
        if self.height(x,y)>12.5:raise ValueError('지면이 너무 높아 현재 순항 높이에서 접근할 수 없습니다')
        points=[(x,y)]
        for distance in np.arange(2.,search_m+.01,2.):
            points.extend((x+distance*math.cos(a),y+distance*math.sin(a)) for a in np.linspace(0,2*math.pi,max(16,int(distance*3)),endpoint=False))
        for px,py in points:
            try:g=self.validate(px,py,radius=radius,extra=extra)
            except ValueError:continue
            return dict(g,requested_xy=[x,y],offset_m=round(math.hypot(px-x,py-y),3))
        raise ValueError('선택 위치 주변 20m에서 접근 가능한 평평한 지면을 찾지 못했습니다')
