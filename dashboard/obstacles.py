"""Validated, session-owned scene obstacles; registered changes update global routing."""
import math
import threading
import time
import uuid

WIDTH_M = 3.0
HEIGHT_M = 32.0
MIN_CLEARANCE_M = 8.0
ODOM_MAX_AGE_SEC = 2.0
MAX_OBSTACLES = 20


def dimensions(body):
    values=[body.get('width',3.),body.get('depth',body.get('width',3.)),body.get('height',32.)]
    if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in values):raise ValueError('장애물 크기는 유한한 숫자여야 합니다')
    if not all(1<=v<=12 for v in values[:2]) or not 1<=values[2]<=40:raise ValueError('가로·세로 1~12m, 높이 1~40m 범위로 설정하세요')
    return tuple(map(float,values))


def validate_position(body, odom, odom_time, now=None, policy=None, extra=()):
    now = time.monotonic() if now is None else now
    if not isinstance(body, dict):
        raise ValueError("좌표 객체가 필요합니다.")
    coords = [body.get("x"), body.get("y")]
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or
           not math.isfinite(v) for v in coords):
        raise ValueError("x와 y는 유한한 숫자여야 합니다.")
    x, y = coords
    width,depth,height=dimensions(body)
    if policy is not None:policy.validate(x,y,radius=math.hypot(width/2,depth/2)+.2,extra=extra)
    if policy is None and not (-260 <= x <= 240 and -130 <= y <= 120):
        raise ValueError("지도 범위를 벗어난 좌표입니다.")
    if odom is None or now - odom_time > ODOM_MAX_AGE_SEC:
        raise ValueError("최신 드론 위치가 없습니다. ROS 연결을 확인하세요.")
    # Enclosing circle protects all square corners and the 0.45m drone footprint.
    guard = MIN_CLEARANCE_M + math.hypot(width / 2, depth / 2) + 0.45
    if math.hypot(x - odom[0], y - odom[1]) < guard:
        raise ValueError("기체 외곽과 장애물 사이 최소 8m 여유가 필요합니다.")
    return float(x), float(y)


def obstacle_sdf(name, x, y, width=WIDTH_M, depth=WIDTH_M, height=HEIGHT_M, ground_z=0.):
    size = f"{float(width)} {float(depth)} {float(height)}"
    return f'''<sdf version="1.6"><model name="{name}"><static>true</static>
<pose>{x} {y} {ground_z + height / 2} 0 0 0</pose><link name="body">
<collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
<visual name="visual"><geometry><box><size>{size}</size></box></geometry>
<material><ambient>0.9 0.25 0.08 1</ambient><diffuse>0.9 0.25 0.08 1</diffuse></material>
</visual></link></model></sdf>'''


class ObstacleManager:
    def __init__(self, shared, spawn, delete):
        self.shared, self.spawn, self.delete = shared, spawn, delete
        self.lock = threading.Lock()
        self.prefix = "dashboard_obstacle_" + uuid.uuid4().hex[:12]
        self.counter = 0

    def preview(self, body):
        with self.shared.lock:
            service=getattr(self.shared,'ground_service',None)
            policy=service.policy if service else None
            x,y=validate_position(body,self.shared.odom,self.shared.odom_time,policy=policy,extra=self.shared.obstacles)
            if len(self.shared.obstacles)>=MAX_OBSTACLES:raise ValueError('임시 장애물은 최대20개입니다')
            w,d,h=dimensions(body)
            z=policy.height(x,y) if policy else 0.
            return dict(x=x,y=y,width=w,depth=d,height=h,ground_z=z)

    def delete_one(self, name):
        with self.lock:
            with self.shared.lock:
                obstacle=next((o for o in self.shared.obstacles if o['name']==name and name.startswith(self.prefix+'_')),None)
            if obstacle is None:raise ValueError('현재 세션에서 추가한 장애물만 삭제할 수 있습니다')
            try:self.delete(name)
            except (RuntimeError,TimeoutError):
                with self.shared.lock:obstacle['status']='unknown'
                raise
            with self.shared.lock:self.shared.obstacles.remove(obstacle)
            return dict(ok=True,deleted=[name])

    def place(self, body):
        with self.lock:
            spec=self.preview(body)
            x,y=spec['x'],spec['y']
            with self.shared.lock:
                if len(self.shared.obstacles) >= MAX_OBSTACLES:
                    raise ValueError("임시 장애물은 최대 20개입니다.")
                self.counter += 1
                name = f"{self.prefix}_{self.counter}"
                obstacle = dict(spec,name=name,status="pending")
                self.shared.obstacles.append(obstacle)
            try:
                self.spawn(name, obstacle_sdf(name, x, y, spec['width'],spec['depth'],spec['height'],spec['ground_z']))
            except TimeoutError:
                with self.shared.lock:
                    obstacle["status"] = "unknown"
                raise
            except Exception:
                with self.shared.lock:
                    self.shared.obstacles.remove(obstacle)
                raise
            with self.shared.lock:
                obstacle["status"] = "active"
            return dict(obstacle)

    def clear(self):
        with self.lock:
            with self.shared.lock:
                owned = list(self.shared.obstacles)
            deleted, failures = [], []
            for obstacle in owned:
                try:
                    self.delete(obstacle["name"])
                except (RuntimeError, TimeoutError) as exc:
                    failures.append({"name": obstacle["name"], "error": str(exc)})
                    continue
                with self.shared.lock:
                    self.shared.obstacles.remove(obstacle)
                deleted.append(obstacle["name"])
            return {"ok": not failures, "deleted": deleted, "failures": failures}



def points_ahead(route, position):
    """Return points 20–34 m ahead of the closest projection onto the route."""
    segments=[]
    traveled=0.
    nearest=(math.inf,0.)
    for a,b in zip(route,route[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1]
        length=math.hypot(dx,dy)
        if length<.001:continue
        t=max(0.,min(1.,((position[0]-a[0])*dx+(position[1]-a[1])*dy)/length**2))
        nearest=min(nearest,(math.dist(position,(a[0]+t*dx,a[1]+t*dy)),traveled+t*length))
        segments.append((traveled,length,a,dx,dy))
        traveled+=length
    for distance in (24,20,28,32,34):
        goal=nearest[1]+distance
        if goal+10>traveled:continue
        for start,length,a,dx,dy in segments:
            if start<=goal<=start+length:
                t=(goal-start)/length
                yield a[0]+t*dx,a[1]+t*dy
                break
