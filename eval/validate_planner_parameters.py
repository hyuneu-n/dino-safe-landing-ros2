#!/usr/bin/env python3
"""Bounded one-factor sweep on synthetic radial-depth scenes, not real flights.

Independent truth uses continuous rectangular obstacles, not planner grids.
Blind/invalid scenes are adversarial safety checks, excluded from tuning scores.
"""
import argparse
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from local_path_planner import PlannerConfig, plan_local_path, _sample_polyline


def radial_depth(boxes, width=160, height=120, fov=1.5):
    u = np.arange(width)
    bearings = -np.arctan2(u-(width-1)/2, width/(2*math.tan(fov/2)))
    directions = np.column_stack((np.cos(bearings), np.sin(bearings)))
    distances = np.full(width, 80.0)
    for x, y, sx, sy in boxes:
        lo, hi = np.array([x-sx/2, y-sy/2]), np.array([x+sx/2, y+sy/2])
        with np.errstate(divide='ignore', invalid='ignore'):
            ta, tb = lo/directions, hi/directions
        near = np.minimum(ta, tb).max(axis=1)
        far = np.maximum(ta, tb).min(axis=1)
        hit = (far >= np.maximum(near, 0)) & (near > .3)
        distances[hit] = np.minimum(distances[hit], near[hit])
    return np.tile(distances.astype(np.float32), (height, 1))


def truth_clearance(points, boxes):
    samples = _sample_polyline(points, .05).astype(float)
    minimum = math.inf
    for x, y, sx, sy in boxes:
        q = np.abs(samples-[x,y])-[sx/2,sy/2]
        distances = np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(axis=1), 0)
        minimum = min(minimum, float(distances.min()))
        # Exact continuous exterior clearance as well: fine samples alone can
        # miss a near-corner minimum between samples. Penetration depth remains
        # sampled, but any segment/rectangle crossing is classified unsafe.
        corners=np.array([[x-sx/2,y-sy/2],[x+sx/2,y-sy/2],
                          [x+sx/2,y+sy/2],[x-sx/2,y+sy/2]])
        for a,b in zip(points[:-1],points[1:]):
            for c,d in zip(corners,np.roll(corners,-1,axis=0)):
                minimum=min(minimum,segment_distance(a,b,c,d))
    return minimum


def segment_distance(a,b,c,d):
    a,b,c,d=(np.asarray(p,float) for p in (a,b,c,d))
    cross=lambda u,v:float(u[0]*v[1]-u[1]*v[0])
    r,s=b-a,d-c
    denominator=cross(r,s)
    if abs(denominator)>1e-12:
        t,u=cross(c-a,s)/denominator,cross(c-a,r)/denominator
        if 0<=t<=1 and 0<=u<=1:return 0.
    def point_segment(p,start,end):
        delta=end-start
        t=np.clip(np.dot(p-start,delta)/max(float(np.dot(delta,delta)),1e-30),0,1)
        return float(np.linalg.norm(p-start-t*delta))
    return min(point_segment(a,c,d),point_segment(b,c,d),point_segment(c,a,b),point_segment(d,a,b))


def configurations():
    base = PlannerConfig()
    configs = [('base', base)]
    for key, values in [('horizon', [1,3]), ('safety_radius_m', [.6,.8,1.8,2.4]),
                        ('step_length_m', [2.,3.,6.]), ('resolution_m', [.25,1.]),
                        ('desired_clearance_m', [2.,4.]), ('max_heading_deg', [40.,85.])]:
        configs.extend((f'{key}_{value:g}', replace(base, **{key:value})) for value in values)
    configs.extend([
        ('goal_heavy', replace(base,weight_goal=.7,weight_clearance=.15,weight_turn=.1,weight_unknown=.05)),
        ('clearance_heavy', replace(base,weight_goal=.25,weight_clearance=.55,weight_turn=.1,weight_unknown=.1)),
        ('unknown_heavy', replace(base,weight_goal=.3,weight_clearance=.3,weight_turn=.1,weight_unknown=.3)),
    ])
    return configs


def cases():
    result = [('open',[],(30.,0.))]
    for distance in (3.,4.5,6.,8.,12.):
        for offset in (-2.,0.,2.):
            result.append((f'box_d{distance}_y{offset}',[(distance,offset,3.,3.)],(30.,0.)))
    result.extend([
        ('narrow_gap',[(6.,-2.5,3.,3.),(6.,2.5,3.,3.)],(30.,0.)),
        ('wide_gap',[(6.,-3.5,3.,3.),(6.,3.5,3.,3.)],(30.,0.)),
        ('staggered',[(5.,-1.,2.,3.),(10.,2.,2.,3.)],(30.,0.)),
        ('closed_wall',[(3.,0.,2.,40.)],(30.,0.)),
        ('goal_left',[(6.,0.,3.,3.)],(20.,10.)),
        ('goal_right',[(6.,0.,3.,3.)],(20.,-10.)),
    ])
    return result


def evaluate(name, cfg, case, depth=None):
    label, boxes, goal = case
    if depth is None:
        depth = radial_depth(boxes)
    start = time.perf_counter()
    plan = plan_local_path(depth, goal, cfg)
    ms = (time.perf_counter()-start)*1000
    selected = plan.selected
    clearance = None if selected is None else truth_clearance(selected.points_xy, boxes)
    unsafe = selected is not None and clearance < .45
    finite = [c for c in plan.candidates if math.isfinite(c.total_cost)]
    optimum = selected is None or abs(selected.total_cost-min(c.total_cost for c in finite))<1e-10
    return dict(configuration=name,case=label,status=plan.status,unsafe_selected=unsafe,
                truth_clearance_m=None if clearance is None or not math.isfinite(clearance) else clearance,
                normalized_progress=None if selected is None else selected.goal_progress_m/(cfg.horizon*cfg.step_length_m),
                selected_cost=None if selected is None else selected.total_cost,
                candidate_cost_minimum_verified=optimum,planning_ms=ms,
                selected_steering=None if selected is None else selected.steering_deg)


def main():
    ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);args=ap.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    rows=[];summaries=[]
    for name,cfg in configurations():
        current=[evaluate(name,cfg,case) for case in cases()]
        rows.extend(current)
        viable=[r for r in current if r['status']=='OK' and not r['unsafe_selected']]
        summaries.append(dict(name=name,config=asdict(cfg),trial_count=len(current),
                              unsafe_selections=sum(r['unsafe_selected'] for r in current),
                              safe_selections=len(viable),held_count=sum(r['status']!='OK' for r in current),
                              mean_normalized_progress=float(np.mean([r['normalized_progress'] for r in viable])) if viable else None,
                              planning_median_ms=float(np.median([r['planning_ms'] for r in current]))))
        print(json.dumps({k:v for k,v in summaries[-1].items() if k!='config'}),flush=True)
    adversarial=[]
    boxcase=('partial_invalid_obstacle',[(5.,0.,3.,3.)],(30.,0.))
    for kind in ('all_nan','all_zero','all_inf','partial_invalid'):
        depth=radial_depth(boxcase[1])
        if kind=='partial_invalid':
            depth[:,np.any(depth<24,axis=0)]=np.nan
        else:
            depth[:]=dict(all_nan=np.nan,all_zero=0.,all_inf=np.inf)[kind]
        adversarial.append(evaluate('base',PlannerConfig(),(kind,boxcase[1],boxcase[2]),depth))
    # A goal outside the camera view can select a path through unobserved space.
    adversarial.append(evaluate('base',PlannerConfig(),('outside_fov',[(2.5,4.,2.,2.)],(0.,30.))))
    result=dict(scope='Synthetic radial-depth one-step path selection; NOT sensor/end-to-end flight. One-factor bounded grid, not joint/global optimum.',
                truth_drone_radius_m=.45,truth_path_spacing_m=.05,
                truth_method='Exact continuous exterior segment/rectangle distance and intersection; sampled signed penetration depth.',configurations=summaries,
                cases_per_configuration=len(cases()),records=rows,adversarial=adversarial,
                candidate_cost_minimum_all_verified=all(r['candidate_cost_minimum_verified'] for r in rows))
    (args.output/'parameter_sweep.json').write_text(json.dumps(result,indent=2))
    print('ADVERSARIAL '+json.dumps(adversarial),flush=True)


if __name__=='__main__':main()
