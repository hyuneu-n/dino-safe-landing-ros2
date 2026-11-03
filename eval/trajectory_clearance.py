#!/usr/bin/env python3
"""계획 로그 궤적과 SDF의 명시적 box/cylinder 충돌체 사이 최소 여유 계산."""
from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


# delivery_drone 모델의 모터 중심은 (±0.21, ±0.21)m이고 프로펠러 반경은
# 0.15m다. 따라서 수평면에서 모든 프로펠러를 감싸는 최소 원의 반경은
# hypot(0.21, 0.21) + 0.15 = 0.44698...m다. 감사에서는 0.45m로 올림한다.
DEFAULT_DRONE_RADIUS_M = 0.45


def _pose(text):
    values = [float(v) for v in (text or "0 0 0 0 0 0").split()]
    return (values + [0.0] * 6)[:6]


def load_obstacles(world_path, flight_z=22.0, drone_half_height=0.25):
    root = world_path if isinstance(world_path, ET.ElementTree) else ET.parse(world_path)
    obstacles = []
    for model in root.findall(".//world/model"):
        if model.get("name") == "delivery_drone":
            continue
        mp = _pose(model.findtext("pose"))
        for collision in model.findall("./link/collision"):
            cp = _pose(collision.findtext("pose"))
            yaw = mp[5] + cp[5]
            x = mp[0] + cp[0] * math.cos(mp[5]) - cp[1] * math.sin(mp[5])
            y = mp[1] + cp[0] * math.sin(mp[5]) + cp[1] * math.cos(mp[5])
            z = mp[2] + cp[2]
            size = collision.findtext("./geometry/box/size")
            radius = collision.findtext("./geometry/cylinder/radius")
            if size:
                sx, sy, sz = map(float, size.split())
                if z + sz / 2 < flight_z - drone_half_height or z - sz / 2 > flight_z + drone_half_height:
                    continue
                obstacles.append({"name": model.get("name"), "kind": "box", "x": x, "y": y,
                                  "yaw": yaw, "sx": sx, "sy": sy})
            elif radius:
                length = float(collision.findtext("./geometry/cylinder/length"))
                if z + length / 2 < flight_z - drone_half_height or z - length / 2 > flight_z + drone_half_height:
                    continue
                obstacles.append({"name": model.get("name"), "kind": "cylinder", "x": x, "y": y,
                                  "radius": float(radius)})
    return obstacles


def _signed_surface_distance(point, obstacle):
    px, py = float(point[0]), float(point[1])
    if obstacle["kind"] == "cylinder":
        return math.hypot(px - obstacle["x"], py - obstacle["y"]) - obstacle["radius"]
    c, s = math.cos(obstacle["yaw"]), math.sin(obstacle["yaw"])
    dx, dy = px - obstacle["x"], py - obstacle["y"]
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    qx, qy = abs(lx) - obstacle["sx"] / 2, abs(ly) - obstacle["sy"] / 2
    outside = math.hypot(max(qx, 0.0), max(qy, 0.0))
    if qx <= 0 and qy <= 0:
        return -min(-qx, -qy)
    return outside


def sample_trajectory(positions, spacing_m=0.1):
    if not positions:
        return np.empty((0, 2), np.float32)
    samples = [np.asarray(positions[0][:2], np.float32)]
    for a, b in zip(positions[:-1], positions[1:]):
        a = np.asarray(a[:2], np.float32)
        b = np.asarray(b[:2], np.float32)
        distance = float(np.linalg.norm(b - a))
        n = max(1, int(math.ceil(distance / spacing_m)))
        samples.extend(a + (b - a) * (i / n) for i in range(1, n + 1))
    return np.asarray(samples, np.float32)


class ObstacleIndex:
    """Exact nearest surface with vectorized enclosing-circle lower bounds."""
    def __init__(self, obstacles):
        self.obstacles = obstacles
        self.centers = np.asarray([[o['x'], o['y']] for o in obstacles], dtype=float).reshape(-1, 2)
        self.radii = np.asarray([o['radius'] if o['kind'] == 'cylinder' else
                                 math.hypot(o['sx']/2, o['sy']/2) for o in obstacles])

    def nearest(self, point):
        if not self.obstacles:
            return math.inf, None
        lower = np.linalg.norm(self.centers - np.asarray(point[:2]), axis=1) - self.radii
        first = int(np.argmin(lower))
        upper = _signed_surface_distance(point, self.obstacles[first])
        candidates = np.flatnonzero(lower <= upper + 1e-9)
        return min((_signed_surface_distance(point, self.obstacles[int(i)]),
                    self.obstacles[int(i)]['name']) for i in candidates)


def audit_trajectory(positions, world_path, flight_z=22.0,
                     drone_radius_m=DEFAULT_DRONE_RADIUS_M,
                     spacing_m=0.1):
    obstacles = load_obstacles(world_path, flight_z)
    samples = sample_trajectory(positions, spacing_m)
    if not len(samples) or not obstacles:
        return {"explicit_obstacle_count": len(obstacles), "trajectory_sample_count": len(samples),
                "minimum_surface_clearance_m": None, "nearest_obstacle": None,
                "collision_sample_count": 0}
    minimum = math.inf
    nearest = None
    collision_samples = 0
    index = ObstacleIndex(obstacles)
    for point in samples:
        distance, name = index.nearest(point)
        if distance < minimum:
            minimum, nearest = distance, name
        if distance < drone_radius_m:
            collision_samples += 1
    return {
        "explicit_obstacle_count": len(obstacles),
        "trajectory_sample_count": len(samples),
        "minimum_surface_clearance_m": minimum,
        "nearest_obstacle": nearest,
        "drone_radius_m": drone_radius_m,
        "collision_sample_count": collision_samples,
        "collision_free": collision_samples == 0,
    }
