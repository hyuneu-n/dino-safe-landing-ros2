"""Display geometry from the preserved SDF; not a collision certificate."""
import hashlib
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
if str(PROJECT) not in sys.path:
    sys.path.insert(0, str(PROJECT))
from eval.audit_mesh_flight import load_meshes, clip_z


def convex_hull(points):
    points = sorted(set((round(float(p[0]), 4), round(float(p[1]), 4)) for p in points))
    if len(points) < 3:
        return points
    def cross(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    halves = []
    for sequence in (points, reversed(points)):
        half = []
        for p in sequence:
            while len(half) >= 2 and cross(half[-2], half[-1], p) <= 0:
                half.pop()
            half.append(p)
        halves.append(half[:-1])
    return halves[0]+halves[1]


def pose_matrix(text):
    x, y, z, r, p, yaw = map(float, (text or '0 0 0 0 0 0').split())
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(yaw), math.sin(yaw)
    m = np.eye(4)
    m[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                    [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    m[:3, 3] = [x, y, z]
    return m


def build_city_map(world, manifest, cruise_z=22.):
    world = Path(world)
    tree = ET.parse(world)
    features, unsupported = [], []
    def feature(name, points, kind):
        lo, hi = points[:, 2].min(), points[:, 2].max()
        if hi < .5 or name in ('ground_collision', 'ground_plane'):
            return
        hull = convex_hull(points[:, :2])
        if len(hull) < 3:
            return
        item = dict(name=name, polygon=hull, z_min=round(float(lo), 3),
                    z_max=round(float(hi), 3), kind=kind,
                    cruise_blocking=bool(lo <= cruise_z+.3 and hi >= cruise_z-.3))
        features.append(item)
        return item
    for model in tree.findall('./world/model'):
        if model.get('name') == 'delivery_drone':
            continue
        for link in model.findall('link'):
            for c in link.findall('collision'):
                box, cylinder = c.findtext('geometry/box/size'), c.find('geometry/cylinder')
                if box:
                    sx, sy, sz = map(float, box.split())
                    points = np.array([[x*sx/2, y*sy/2, z*sz/2, 1]
                                       for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
                    kind = 'box'
                elif cylinder is not None:
                    radius, length = float(cylinder.findtext('radius')), float(cylinder.findtext('length'))
                    points = np.array([[radius*math.cos(a), radius*math.sin(a), z*length/2, 1]
                                       for a in np.linspace(0, 2*math.pi, 25)[:-1] for z in (-1, 1)])
                    kind = 'cylinder'
                else:
                    if c.find('geometry/mesh') is None:
                        unsupported.append({'name': model.get('name'), 'reason': 'display geometry unsupported'})
                    continue
                transform = pose_matrix(model.findtext('pose')) @ pose_matrix(link.findtext('pose')) @ pose_matrix(c.findtext('pose'))
                feature(model.get('name'), (points @ transform.T)[:, :3], kind)
    meshes, errors, expected, mesh_hashes = load_meshes(world)
    unsupported.extend(errors)
    for mesh in meshes:
        item = feature(mesh['name'], mesh['triangles'].reshape(-1, 3), 'mesh_convex_footprint')
        if item is not None:
            # Clip individual triangles before projecting: a distant mountain must
            # never make its entire terrain convex hull look occupied at cruise.
            relevant = (mesh['lo'][:, 2] <= cruise_z+.3) & (mesh['hi'][:, 2] >= cruise_z-.3)
            clipped = []
            for triangle in mesh['triangles'][relevant]:
                polygon = clip_z(clip_z(list(triangle), cruise_z-.3, True), cruise_z+.3, False)
                if len(polygon) >= 2:
                    clipped.append([[round(float(p[0]), 4), round(float(p[1]), 4)] for p in polygon])
            item['cruise_polygons'] = clipped
    def area(feature):
        p = feature['polygon']
        return abs(sum(a[0]*b[1]-b[0]*a[1] for a, b in zip(p, p[1:]+p[:1])))/2
    features.sort(key=area, reverse=True)
    landmarks = [{k: s[k] for k in ('id', 'label', 'x', 'y', 'z')} for s in manifest.get('landing_spots', [])]
    points = [p for f in features for p in f['polygon']] + [manifest.get('start_xy', [-210, -88])]
    xy = np.array(points)
    bounds = [float(xy[:, 0].min()-20), float(xy[:, 1].min()-20),
              float(xy[:, 0].max()+20), float(xy[:, 1].max()+20)]
    relevant = [s for s in landmarks if s['id'] in ('campus_delivery', 'mcdonalds_delivery', 'subway_delivery', 'civic_plaza')]
    mission_xy = np.array([manifest.get('start_xy', [-210, -88])]+[[s['x'], s['y']] for s in relevant])
    mission_bounds = [float(mission_xy[:, 0].min()-65), float(mission_xy[:, 1].min()-65),
                      float(mission_xy[:, 0].max()+65), float(mission_xy[:, 1].max()+65)]
    return dict(mission_bounds=mission_bounds, frame='world', units='m', cruise_altitude_m=cruise_z, bounds=bounds,
                features=features, landmarks=landmarks,
                world_sha256=hashlib.sha256(world.read_bytes()).hexdigest(),
                source=world.name, mesh_count=expected, unsupported=unsupported,
                mesh_asset_sha256=mesh_hashes,
                display_geometry='Collision box/cylinder projection; mesh XY convex hull (may overfill concavities). Cruise mesh geometry projects individual triangles clipped to z22±0.3m (no terrain convex-hull occupation). Display only, not a clearance certificate.')
