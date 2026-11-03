"""Validated, session-owned Gazebo obstacles (no planner ground-truth input)."""
import math
import threading
import time
import uuid

WIDTH_M = 3.0
HEIGHT_M = 32.0
MIN_CLEARANCE_M = 8.0
ODOM_MAX_AGE_SEC = 2.0
MAX_OBSTACLES = 20


def validate_position(body, odom, odom_time, now=None):
    now = time.monotonic() if now is None else now
    if not isinstance(body, dict):
        raise ValueError("좌표 객체가 필요합니다.")
    coords = [body.get("x"), body.get("y")]
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or
           not math.isfinite(v) for v in coords):
        raise ValueError("x와 y는 유한한 숫자여야 합니다.")
    x, y = coords
    if not (-260 <= x <= 240 and -130 <= y <= 120):
        raise ValueError("지도 범위를 벗어난 좌표입니다.")
    if odom is None or now - odom_time > ODOM_MAX_AGE_SEC:
        raise ValueError("최신 드론 위치가 없습니다. ROS 연결을 확인하세요.")
    # Enclosing circle protects all square corners and the 0.45m drone footprint.
    guard = MIN_CLEARANCE_M + math.hypot(WIDTH_M / 2, WIDTH_M / 2) + 0.45
    if math.hypot(x - odom[0], y - odom[1]) < guard:
        raise ValueError("기체 외곽과 장애물 사이 최소 8m 여유가 필요합니다.")
    return float(x), float(y)


def obstacle_sdf(name, x, y):
    size = f"{WIDTH_M} {WIDTH_M} {HEIGHT_M}"
    return f'''<sdf version="1.6"><model name="{name}"><static>true</static>
<pose>{x} {y} {HEIGHT_M / 2} 0 0 0</pose><link name="body">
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

    def place(self, body):
        with self.lock:
            with self.shared.lock:
                x, y = validate_position(body, self.shared.odom, self.shared.odom_time)
                if len(self.shared.obstacles) >= MAX_OBSTACLES:
                    raise ValueError("임시 장애물은 최대 20개입니다.")
                self.counter += 1
                name = f"{self.prefix}_{self.counter}"
                obstacle = dict(name=name, x=x, y=y, width=WIDTH_M,
                                height=HEIGHT_M, status="pending")
                self.shared.obstacles.append(obstacle)
            try:
                self.spawn(name, obstacle_sdf(name, x, y))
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
