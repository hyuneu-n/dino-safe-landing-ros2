"""Known-map geometric planning: 8-connected A* and bounded seeded RRT*.

No force/wind model. Altitude-clipped triangle AABBs are conservative; no claim of
optimal continuous-space paths. Unsupported geometry fails closed.
"""
from dataclasses import dataclass
import heapq,math,time
from pathlib import Path
import numpy as np
from eval.trajectory_clearance import load_obstacles
from eval.audit_mesh_flight import load_meshes,clip_z

@dataclass
class Grid:
    blocked:np.ndarray
    origin:tuple
    resolution:float

    def index(self,point):
        return tuple(np.rint((np.asarray(point)-self.origin)/self.resolution).astype(int))

    def point(self,index):return np.asarray(self.origin)+np.asarray(index)*self.resolution

    def free(self,point):
        x,y=self.index(point);h,w=self.blocked.shape
        return 0<=x<w and 0<=y<h and not self.blocked[y,x]

    def segment_free(self,a,b):
        a,b=np.asarray(a,float),np.asarray(b,float)
        n=max(1,math.ceil(np.linalg.norm(b-a)/(self.resolution*.2)))
        points=np.linspace(a,b,n+1)
        indices=np.rint((points-self.origin)/self.resolution).astype(int)
        x,y=indices.T;h,w=self.blocked.shape
        return bool(np.all((x>=0)&(x<w)&(y>=0)&(y<h)) and not np.any(self.blocked[y,x]))

def build_grid(world,start,goal,resolution=1.,clearance=1.2,padding=80.,altitude=22.):
    low=np.floor((np.minimum(start,goal)-padding)/resolution)*resolution
    high=np.ceil((np.maximum(start,goal)+padding)/resolution)*resolution
    shape=np.rint((high-low)/resolution).astype(int)+1
    yy,xx=np.indices((shape[1],shape[0]));xx=low[0]+xx*resolution;yy=low[1]+yy*resolution
    blocked=np.zeros(xx.shape,bool)
    margin=clearance+resolution*math.sqrt(2)/2
    obstacles=load_obstacles(world,altitude,.30)
    for o in obstacles:
        dx,dy=xx-o['x'],yy-o['y']
        if o['kind']=='cylinder':blocked|=dx*dx+dy*dy<=(o['radius']+margin)**2
        else:
            c,s=math.cos(o['yaw']),math.sin(o['yaw'])
            blocked|=(np.abs(c*dx+s*dy)<=o['sx']/2+margin)&(np.abs(-s*dx+c*dy)<=o['sy']/2+margin)
    meshes,unsupported,count,hashes=load_meshes(Path(world))
    if unsupported:raise ValueError(f'Unsupported mesh geometry: {unsupported}')
    active=0
    for mesh in meshes:
        lo,hi=mesh['bounds_lo'],mesh['bounds_hi']
        if lo[2]>altitude+.30 or hi[2]<altitude-.30:continue
        active+=1
        relevant=(mesh['lo'][:,2]<=altitude+.30)&(mesh['hi'][:,2]>=altitude-.30)
        for triangle in mesh['triangles'][relevant]:
            polygon=clip_z(clip_z(list(triangle),altitude-.30,True),altitude+.30,False)
            if not polygon:continue
            polygon=np.asarray(polygon)
            a=np.floor((polygon[:,:2].min(axis=0)-margin-low)/resolution).astype(int)
            b=np.ceil((polygon[:,:2].max(axis=0)+margin-low)/resolution).astype(int)
            a=np.maximum(a,0);b=np.minimum(b,shape-1)
            if np.all(a<=b):blocked[a[1]:b[1]+1,a[0]:b[0]+1]=True
    return Grid(blocked,tuple(low),resolution),dict(altitude_m=altitude,resolution_m=resolution,
        obstacle_inflation_m=clearance,cell_cover_margin_m=resolution*math.sqrt(2)/2,
        explicit_obstacles=len(obstacles),parsed_meshes=count,altitude_active_meshes=active,
        planning_bounds=[low.tolist(),high.tolist()],mesh_policy='Conservative AABBs of triangles clipped to cruise slab; may reject feasible passages; not solid containment',
        scope='Known static SDF prior, not camera-only mapping or SLAM')

def astar(grid,start,goal):
    if not grid.free(start) or not grid.free(goal):return None,{'status':'BLOCKED_ENDPOINT','expanded':0}
    initial,terminal=grid.index(start),grid.index(goal)
    costs={initial:0.};parent={};queue=[(math.dist(initial,terminal),0.,initial)];expanded=0
    while queue:
        _,cost,node=heapq.heappop(queue)
        if cost!=costs.get(node):continue
        expanded+=1
        if node==terminal:
            indices=[node]
            while node!=initial:node=parent[node];indices.append(node)
            path=[np.asarray(start,float)]+[grid.point(n) for n in reversed(indices)]+[np.asarray(goal,float)]
            if not all(grid.segment_free(a,b) for a,b in zip(path[:-1],path[1:])):
                return None,{'status':'UNSAFE_ENDPOINT_CONNECTOR','expanded':expanded}
            return np.asarray(path),{'status':'OK','expanded':expanded,'grid_cost_m':cost*grid.resolution}
        x,y=node;h,w=grid.blocked.shape
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            nx,ny=x+dx,y+dy
            if not 0<=nx<w or not 0<=ny<h or grid.blocked[ny,nx]:continue
            if dx and dy and (grid.blocked[y,nx] or grid.blocked[ny,x]):continue
            next_node=(nx,ny);new=cost+math.hypot(dx,dy)
            if new<costs.get(next_node,math.inf):
                costs[next_node]=new;parent[next_node]=node
                heapq.heappush(queue,(new+math.dist(next_node,terminal),new,next_node))
    return None,{'status':'NO_PATH','expanded':expanded}

def rrtstar(grid,start,goal,seed=0,iterations=3000,step=12.):
    if not grid.free(start) or not grid.free(goal):return None,{'status':'BLOCKED_ENDPOINT','nodes':0}
    rng=np.random.default_rng(seed);nodes=[np.asarray(start,float)];parents=[-1];cost=[0.];children=[set()]
    goal_parent=None
    for _ in range(iterations):
        sample=np.asarray(goal,float) if rng.random()<.15 else grid.point((rng.uniform(0,grid.blocked.shape[1]-1),rng.uniform(0,grid.blocked.shape[0]-1)))
        array=np.asarray(nodes);dist=np.linalg.norm(array-sample,axis=1);near=int(np.argmin(dist))
        point=array[near]+(sample-array[near])*min(1.,step/max(dist[near],1e-12))
        if not grid.segment_free(array[near],point):continue
        distances=np.linalg.norm(array-point,axis=1)
        radius=max(step, min(36.,80*math.sqrt(math.log(len(nodes)+2)/(len(nodes)+1))))
        neighbours=np.flatnonzero(distances<=radius)
        options=[int(n) for n in neighbours if grid.segment_free(array[n],point)]
        if not options:continue
        parent=min(options,key=lambda n:cost[n]+distances[n]);new_cost=cost[parent]+distances[parent]
        index=len(nodes);nodes.append(point);parents.append(parent);cost.append(float(new_cost));children.append(set());children[parent].add(index)
        ancestors=set();p=parent
        while p>=0:ancestors.add(p);p=parents[p]
        for n in options:
            if n in ancestors or new_cost+distances[n]>=cost[n]-1e-9:continue
            delta=new_cost+distances[n]-cost[n];children[parents[n]].discard(n);parents[n]=index;children[index].add(n)
            stack=[n]
            while stack:
                k=stack.pop();cost[k]+=delta;stack.extend(children[k])
        if np.linalg.norm(point-goal)<=step and grid.segment_free(point,goal):
            if goal_parent is None or cost[index]+np.linalg.norm(point-goal)<cost[goal_parent]+np.linalg.norm(nodes[goal_parent]-goal):goal_parent=index
    if goal_parent is None:return None,{'status':'NO_PATH','nodes':len(nodes),'iterations':iterations,'seed':seed}
    path=[np.asarray(goal,float)];p=goal_parent
    while p>=0:path.append(nodes[p]);p=parents[p]
    return np.asarray(path[::-1]),{'status':'OK','nodes':len(nodes),'iterations':iterations,'seed':seed,
        'scope':'Bounded finite seeded RRT* baseline; no finite-run optimality claim'}

def prune_and_resample(path,grid,max_segment=12.):
    result=[path[0]];i=0
    while i<len(path)-1:
        j=len(path)-1
        while j>i+1 and not grid.segment_free(path[i],path[j]):j-=1
        a,b=path[i],path[j];n=max(1,math.ceil(np.linalg.norm(b-a)/max_segment))
        result.extend(np.linspace(a,b,n+1)[1:]);i=j
    return np.asarray(result)
