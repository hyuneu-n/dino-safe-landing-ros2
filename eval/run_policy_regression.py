#!/usr/bin/env python3
"""Repeat goal regression, controlled front-input faults, and expected safe abort."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from eval.run_city_parameter_validation import summarize


def main():
    ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);ap.add_argument('--extra-normal',action='store_true');args=ap.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    specs=[]
    for repeat in (1,2):
        for name,destination in [('mcdonalds','mcdonalds_delivery'),('civic','civic_plaza'),('subway','subway_delivery')]:
            specs.append(dict(label=f'final_{name}_r{repeat}',destination=destination,kind='normal',repeat=repeat))
    specs.extend([dict(label='front_faults',destination='mcdonalds_delivery',kind='front_faults'),
                  dict(label='down_fault_abort',destination='mcdonalds_delivery',kind='down_fault_abort')])
    if args.extra_normal:
        specs=[dict(label='final_mcdonalds_r3',destination='mcdonalds_delivery',kind='normal',repeat=3),
               dict(label='final_civic_r3',destination='civic_plaza',kind='normal',repeat=3)]
    protocol_name='extra_normal_protocol.json' if args.extra_normal else 'regression_protocol.json'
    result_name='extra_normal_regression.json' if args.extra_normal else 'policy_regression.json'
    (out/protocol_name).write_text(json.dumps(dict(specs=specs,arrival_tolerance_m=2,
        candidate_goal_radius_m=1.5,source_world=str(ROOT/'worlds/generated/metropolis_seed0.world'),
        scope='Six normal flights, one controlled ROS front-input corruption flight, one expected no-down-observation safe abort. Kinematic simulator, not hardware.'),indent=2))
    rows=[]
    for spec in specs:
        directory=out/spec['label'];directory.mkdir(parents=True,exist_ok=True)
        if (directory/'flight_check.json').exists():
            print('REUSE '+spec['label'],flush=True)
            exit_code=0 if json.loads((directory/'flight_check.json').read_text())['passed'] else 1
        else:
            env=os.environ.copy()
            env.update(VALIDATION_ARRIVAL_TOLERANCE='2',VALIDATION_DESTINATION=spec['destination'],
                       VALIDATION_INJECT_DEPTH_FAILURES='1' if spec['kind']=='front_faults' else '0',
                       VALIDATION_DOWN_DEPTH_FAILURE='1' if spec['kind']=='down_fault_abort' else '0',
                       LOCAL_PLANNER_CONFIG_JSON='{}',LOCAL_PLANNER_HORIZON='2')
            print('START '+spec['label'],flush=True)
            with (directory/'runner.log').open('w') as log:
                result=subprocess.run(['bash',str(ROOT/'eval/run_metropolis_obstacle.sh'),str(directory)],
                                      cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT)
            exit_code=result.returncode
        (directory/'process_exit.json').write_text(json.dumps({'flight_runner_exit_code':exit_code}))
        mesh_exit=None
        if (directory/'flight_samples.json').exists():
            with (directory/'mesh_audit.log').open('w') as log:
                mesh_exit=subprocess.run(['python3',str(ROOT/'eval/audit_mesh_flight.py'),str(directory)],
                                         cwd=ROOT,stdout=log,stderr=subprocess.STDOUT).returncode
            if not (directory/'planner_summary.json').exists():
                with (directory/'summary.log').open('w') as log:
                    subprocess.run(['python3',str(ROOT/'eval/summarize_planner_log.py'),str(directory/'planner.jsonl'),
                                    '--world',str(directory/'audit_world.world'),'--json',str(directory/'planner_summary.json'),
                                    '--markdown',str(directory/'planner_summary.md')],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
        row=summarize(directory,spec,exit_code,mesh_exit)
        check=json.loads((directory/'flight_check.json').read_text()) if (directory/'flight_check.json').exists() else {}
        row['final_mission']=check.get('final_mission')
        fault=json.loads((directory/'depth_fault_hold.json').read_text()) if (directory/'depth_fault_hold.json').exists() else None
        row['fault_hold_passed']=fault['passed'] if fault else None
        if spec['kind']=='down_fault_abort':
            row['expected_outcome_passed']=bool(row.get('trajectory_collision_samples')==0 and row.get('mesh_surface_clear')
                 and row.get('conservative_primitive_body_clearance_lower_bound_m',-1)>0
                 and str(row['final_mission']).startswith('ABORTED') and fault and fault['passed'])
        else:
            row['expected_outcome_passed']=row['strict_passed'] and (spec['kind']=='normal' or bool(fault and fault['passed']))
        rows.append(row)
        (out/result_name).write_text(json.dumps(dict(completed=len(rows),planned=len(specs),runs=rows),indent=2))
        print('RESULT '+json.dumps(row),flush=True)
    return 0 if all(r['expected_outcome_passed'] for r in rows) else 1


if __name__=='__main__':raise SystemExit(main())
