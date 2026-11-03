#!/usr/bin/env python3
"""Serial matched-scenario validation; keeps every failure, no silent retries."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import time


ROOT=Path(__file__).resolve().parents[1]


def summarize(directory,spec,exit_code,mesh_exit):
    result=dict(**spec,exit_code=exit_code,mesh_audit_exit_code=mesh_exit)
    path=directory/'run_result_with_endpoint.json'
    if not path.exists():path=directory/'run_result.json'
    if path.exists():result.update(json.loads(path.read_text()))
    else:result['overall_passed']=False
    if 'minimum_horizontal_surface_clearance_m' in result:
        result['conservative_primitive_body_clearance_lower_bound_m']=result['minimum_horizontal_surface_clearance_m']-.45-.05
    path=directory/'flight_check.json'
    if path.exists():
        check=json.loads(path.read_text())
        result['actual_obstacle_xy']=[check['placed']['x'],check['placed']['y']]
        result['depth_obstacle_seen']=check['depth_obstacle_seen']
    path=directory/'mesh_flight_audit.json'
    if path.exists():
        mesh=json.loads(path.read_text())
        result.update(mesh_surface_clear=mesh['mesh_surface_clear'],mesh_overlap_samples=mesh['surface_overlap_samples'],
                      parsed_mesh_count=mesh['parsed_mesh_count'],unsupported_mesh_count=len(mesh['unsupported']))
    path=directory/'planner_summary.json'
    if path.exists():
        plan=json.loads(path.read_text())
        result.update(plan_ms_median=plan['plan_ms_median'],plan_ms_p95=plan['plan_ms_p95'],
                      status_counts=plan['status_counts'])
    path=directory/'flight_samples.json'
    if path.exists():
        positions=json.loads(path.read_text())['positions']
        result['odom_path_length_m']=sum(math.dist(a[1:],b[1:]) for a,b in zip(positions[:-1],positions[1:]))
    result['strict_passed']=bool(result['overall_passed'] and result.get('mesh_surface_clear') and
                                 result.get('goal_distance_m',math.inf)<=2 and
                                 result.get('conservative_primitive_body_clearance_lower_bound_m',-math.inf)>0 and exit_code==0)
    return result


def main():
    ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);args=ap.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    configs=[('base',{}),('radius08',{'safety_radius_m':.8}),('grid025',{'resolution_m':.25})]
    specs=[dict(label=f'{name}_a{ahead}',configuration=name,overrides=cfg,ahead=ahead,destination='mcdonalds_delivery')
           for name,cfg in configs for ahead in (22,18,26)]
    specs.extend(dict(label=f'base_{destination}',configuration='base',overrides={},ahead=22,destination=destination)
                 for destination in ('civic_plaza','subway_delivery'))
    (out/'protocol.json').write_text(json.dumps(dict(specs=specs,arrival_tolerance_m=2,
        source_world=str(ROOT/'worlds/generated/metropolis_seed0.world'),
        selection='Bounded synthetic screening nominated radius08 and grid025; base is comparator. Not a joint/global parameter search. Fixed existing 1s memory for H2.'),indent=2))
    rows=[]
    for spec in specs:
        directory=out/spec['label']
        if (directory/'flight_check.json').exists():
            print('REUSE existing measured run '+spec['label'],flush=True)
            process_path=directory/'process_exit.json'
            exit_code=(json.loads(process_path.read_text())['flight_runner_exit_code'] if process_path.exists()
                       else (0 if json.loads((directory/'flight_check.json').read_text()).get('passed') else 1))
        else:
            directory.mkdir(parents=True,exist_ok=True)
            env=os.environ.copy()
            env.update(LOCAL_PLANNER_CONFIG_JSON=json.dumps(spec['overrides']),LOCAL_PLANNER_HORIZON='2',
                       VALIDATION_OBSTACLE_AHEAD=str(spec['ahead']),VALIDATION_ARRIVAL_TOLERANCE='2',
                       VALIDATION_DESTINATION=spec['destination'])
            print('START '+spec['label'],flush=True)
            with (directory/'runner.log').open('w') as log:
                completed=subprocess.run(['bash',str(ROOT/'eval/run_metropolis_obstacle.sh'),str(directory)],
                                         cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT)
            exit_code=completed.returncode
        (directory/'process_exit.json').write_text(json.dumps(dict(flight_runner_exit_code=exit_code)))
        if (directory/'planner.jsonl').exists() and not (directory/'planner_summary.json').exists():
            with (directory/'summary.log').open('w') as log:
                subprocess.run(['python3',str(ROOT/'eval/summarize_planner_log.py'),str(directory/'planner.jsonl'),
                                '--world',str(directory/'audit_world.world'),
                                '--json',str(directory/'planner_summary.json'),
                                '--markdown',str(directory/'planner_summary.md')],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
        if (directory/'mesh_flight_audit.json').exists():
            mesh_exit=0 if json.loads((directory/'mesh_flight_audit.json').read_text())['mesh_surface_clear'] else 1
        elif (directory/'flight_samples.json').exists():
            with (directory/'mesh_audit.log').open('w') as log:
                completed=subprocess.run(['python3',str(ROOT/'eval/audit_mesh_flight.py'),str(directory)],
                                         cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
            mesh_exit=completed.returncode
        else:mesh_exit=None
        row=summarize(directory,spec,exit_code,mesh_exit)
        rows.append(row)
        (out/'city_matrix.json').write_text(json.dumps(dict(completed=len(rows),planned=len(specs),runs=rows),indent=2))
        print('RESULT '+json.dumps(row),flush=True)
        time.sleep(2)


if __name__=='__main__':main()
