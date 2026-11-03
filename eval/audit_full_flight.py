#!/usr/bin/env python3
"""Altitude-aware supplemental audit of explicit SDF boxes/cylinders."""
import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
if __package__:
    from .trajectory_clearance import load_obstacles, ObstacleIndex
else:
    from trajectory_clearance import load_obstacles, ObstacleIndex


def audit(positions, world):
    world = ET.parse(world)
    cache = {}
    minimum = math.inf
    collisions, count = 0, 0
    nearest = None
    segments=list(zip(positions[:-1], positions[1:]))
    # Include the final endpoint; otherwise its nearest sample can be 0.1m
    # away, invalidating the assumed <=0.05m between-sample error bound.
    if positions:
        segments.append((positions[-1],positions[-1]))
    for a, b in segments:
        a, b = np.asarray(a[1:], float), np.asarray(b[1:], float)
        steps = max(1, math.ceil(float(np.linalg.norm(b-a))/.1))
        for i in range(steps):
            point = a+(b-a)*(i/steps)
            # At most 0.05m z quantization error: inflate vertical half-height
            # Actual foot lowest z=-0.20m (highest visual z=+0.085m).
            # Inflate symmetric half-height 0.20 to 0.25m for bin error.
            height = round(float(point[2])*10)/10
            if height not in cache:
                cache[height] = ObstacleIndex(load_obstacles(world, height, drone_half_height=.25))
            index = cache[height]
            count += 1
            distance, name = index.nearest(point)
            if distance < minimum: minimum,nearest=distance,name
            collisions += distance < .45
    return dict(sample_count=count,minimum_surface_clearance_m=None if minimum==math.inf else minimum,
                nearest_obstacle=nearest,collision_samples=int(collisions),collision_free=collisions==0 and count>0,
                drone_radius_m=.45,vertical_half_height_m=.25,
                limitation='Explicit SDF boxes/cylinders only, excludes model:// included meshes; conservative vertical quantization. Not a complete landing-surface or physics validation.')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('directory',type=Path)
    args=parser.parse_args()
    result=audit(json.loads((args.directory/'flight_samples.json').read_text())['positions'],
                 args.directory/'audit_world.world')
    (args.directory/'full_flight_audit.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result))
    if not result['collision_free']:
        raise SystemExit(1)
