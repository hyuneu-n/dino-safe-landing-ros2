#!/usr/bin/env python3
"""Supplemental collision-mesh surface audit, strict unsupported-format reporting.

This is NOT a physics/contact check. Samples <=0.1m; inflate horizontal and
vertical envelopes by 0.05m to cover between-sample movement conservatively.
Mesh interiors at the initial point are not classified; crossing a surface is.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from eval.trajectory_clearance import _pose

NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}


def mesh_triangles(path):
    root=ET.parse(path).getroot()
    if root.findtext('c:asset/c:up_axis',namespaces=NS)!='Z_UP':
        raise ValueError('Only Z_UP assets supported')
    unit=root.find('c:asset/c:unit',NS)
    if unit is not None and float(unit.get('meter','1'))!=1:
        raise ValueError('Non-metre assets unsupported')
    if any(root.findall('.//c:node/c:'+s,NS) for s in ('matrix','translate','rotate','scale')):
        raise ValueError('Scene node transforms unsupported')
    output=[]
    geometries={g.get('id'):g for g in root.findall('c:library_geometries/c:geometry',NS)}
    instances=root.findall('.//c:visual_scene//c:instance_geometry',NS)
    if not instances:raise ValueError('No geometry instances')
    for instance in instances:
        mesh=geometries[instance.get('url').lstrip('#')].find('c:mesh',NS)
        if mesh.findall('c:polylist',NS) or mesh.findall('c:polygons',NS):
            raise ValueError('Only triangles supported')
        sources={}
        for source in mesh.findall('c:source',NS):
            accessor=source.find('c:technique_common/c:accessor',NS)
            array=source.find('c:float_array',NS)
            stride=int(accessor.get('stride','1'))
            offset=int(accessor.get('offset','0'))
            count=int(accessor.get('count'))
            sources[source.get('id')]=np.fromstring(array.text,sep=' ')[offset:offset+count*stride].reshape(count,stride)
        vertices={v.get('id'):v.find("c:input[@semantic='POSITION']",NS).get('source').lstrip('#')
                  for v in mesh.findall('c:vertices',NS)}
        for triangles in mesh.findall('c:triangles',NS):
            inputs=triangles.findall('c:input',NS)
            vertex=next(i for i in inputs if i.get('semantic')=='VERTEX')
            stride=max(int(i.get('offset','0')) for i in inputs)+1
            indices=np.fromstring(triangles.findtext('c:p',namespaces=NS),sep=' ',dtype=int).reshape(-1,stride)
            indices=indices[:,int(vertex.get('offset','0'))].reshape(-1,3)
            output.append(sources[vertices[vertex.get('source').lstrip('#')]][indices,:3])
    if not output:raise ValueError('No triangles')
    return np.concatenate(output)


def clip_z(polygon,z,above):
    output=[]
    for a,b in zip(polygon,polygon[1:]+polygon[:1]):
        ai=a[2]>=z if above else a[2]<=z
        bi=b[2]>=z if above else b[2]<=z
        if ai:output.append(a)
        if ai!=bi:output.append(a+(b-a)*((z-a[2])/(b[2]-a[2])))
    return output


def triangle_xy_distance(point,triangle,half_height=.30):
    polygon=clip_z(list(triangle),point[2]-half_height,True)
    polygon=clip_z(polygon,point[2]+half_height,False) if polygon else []
    if not polygon:return math.inf
    polygon=np.asarray(polygon)[:,:2]
    following=np.roll(polygon,-1,axis=0)
    edges=following-polygon
    rel=point[:2]-polygon
    norm=np.sum(edges*edges,axis=1)
    t=np.clip(np.sum(rel*edges,axis=1)/np.maximum(norm,1e-30),0,1)
    distance=float(np.linalg.norm(rel-edges*t[:,None],axis=1).min())
    cross=edges[:,0]*rel[:,1]-edges[:,1]*rel[:,0]
    area=abs(float(np.sum(polygon[:,0]*following[:,1]-polygon[:,1]*following[:,0])))
    if area>1e-12 and (np.all(cross>=-1e-10) or np.all(cross<=1e-10)):
        distance=0.
    return distance


def load_meshes(world):
    root=ET.parse(world)
    meshes=[];unsupported=[];cache={};expected=0
    for model in root.findall('.//world/model'):
        if model.get('name')=='delivery_drone':continue
        mp=_pose(model.findtext('pose'))
        for collision in model.findall('./link/collision'):
            geometry=collision.find('geometry/mesh')
            if geometry is None:continue
            expected+=1
            try:
                cp=_pose(collision.findtext('pose'))
                if any(abs(v)>1e-12 for v in mp[3:5]+cp[3:5]):raise ValueError('Roll/pitch unsupported')
                if geometry.find('submesh') is not None:raise ValueError('Submesh unsupported')
                uri=geometry.findtext('uri')
                if not uri.startswith('file://'):raise ValueError('Only file:// supported')
                path=Path(uri[7:])
                if path not in cache:cache[path]=mesh_triangles(path)
                triangles=cache[path]*np.array([float(v) for v in geometry.findtext('scale','1 1 1').split()])
                c,s=math.cos(cp[5]),math.sin(cp[5])
                rotation=np.array([[c,-s,0],[s,c,0],[0,0,1]])
                triangles=triangles@rotation.T+cp[:3]
                c,s=math.cos(mp[5]),math.sin(mp[5])
                rotation=np.array([[c,-s,0],[s,c,0],[0,0,1]])
                triangles=triangles@rotation.T+mp[:3]
                meshes.append(dict(name=model.get('name'),triangles=triangles,
                                   lo=triangles.min(axis=1),hi=triangles.max(axis=1),
                                   bounds_lo=triangles.min(axis=(0,1)),bounds_hi=triangles.max(axis=(0,1))))
            except (ValueError,KeyError,StopIteration,OSError) as exc:
                unsupported.append(dict(name=model.get('name'),reason=str(exc)))
    hashes={str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in cache}
    return meshes,unsupported,expected,hashes


def audit(positions,world):
    meshes,unsupported,expected,hashes=load_meshes(world)
    points=[np.asarray(positions[0][1:],float)] if positions else []
    for a,b in zip(positions[:-1],positions[1:]):
        a,b=np.asarray(a[1:],float),np.asarray(b[1:],float)
        n=max(1,math.ceil(float(np.linalg.norm(b-a))/.1))
        points.extend(a+(b-a)*(i/n) for i in range(1,n+1))
    radius,halfheight=.50,.30
    margin=np.array([radius,radius,halfheight])
    hits=[];checks=0
    all_points=np.asarray(points).reshape(-1,3)
    for mesh in meshes:
        nearby=np.flatnonzero(np.all(all_points+margin>=mesh['bounds_lo'],axis=1)&
                              np.all(all_points-margin<=mesh['bounds_hi'],axis=1))
        # Exact broad phase cached by query-space bins; same final predicates.
        # Avoid rescanning every terrain triangle for every odometry sample.
        bins={}
        bin_size=np.array([8.,8.,2.])
        for index in nearby:
            point=all_points[index]
            key=tuple(np.floor(point/bin_size).astype(int))
            if key not in bins:
                bin_lo=np.asarray(key)*bin_size
                bin_hi=bin_lo+bin_size
                bins[key]=np.flatnonzero(np.all(mesh['lo']<=bin_hi+margin,axis=1)&
                                         np.all(mesh['hi']>=bin_lo-margin,axis=1))
            indices=bins[key]
            mask=np.all(mesh['lo'][indices]<=point+margin,axis=1)&np.all(mesh['hi'][indices]>=point-margin,axis=1)
            for triangle in mesh['triangles'][indices[mask]]:
                checks+=1
                distance=triangle_xy_distance(point,triangle,halfheight)
                if distance<radius-1e-9:
                    hits.append(dict(sample=int(index),position=point.tolist(),mesh=mesh['name'],horizontal_distance_m=distance))
                    break
    return dict(mesh_collision_count=expected,parsed_mesh_count=len(meshes),unsupported=unsupported,
                asset_sha256=hashes,
                sample_count=len(points),triangle_checks=checks,surface_overlap_samples=len({h['sample'] for h in hits}),
                mesh_surface_clear=not hits and not unsupported and len(points)>1,
                first_overlaps=hits[:20],horizontal_radius_m=radius,vertical_half_height_m=halfheight,
                sampling_margin_m=.05,
                limitation='Triangle surfaces only; not watertight-solid initial-containment or physics contact. Conservative .05m sampling margin; supports metre Z_UP triangle COLLADA with no node transforms, SDF yaw only.')


def main():
    ap=argparse.ArgumentParser();ap.add_argument('directory',type=Path);args=ap.parse_args()
    positions=json.loads((args.directory/'flight_samples.json').read_text())['positions']
    result=audit(positions,args.directory/'audit_world.world')
    (args.directory/'mesh_flight_audit.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result),flush=True)
    return 0 if result['mesh_surface_clear'] else 1


if __name__=='__main__':sys.exit(main())
