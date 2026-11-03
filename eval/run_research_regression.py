"""Frozen algorithm stack: horizon flights, four goals, ROS fault injections."""
import json,os,sys,subprocess
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from eval.run_city_parameter_validation import summarize

def main():
    out=Path(sys.argv[1]).resolve();out.mkdir(parents=True,exist_ok=True)
    specs=[dict(label=f'mcdonalds_h{h}',destination='mcdonalds_delivery',horizon=h,kind='normal') for h in (1,2,3)]
    specs += [dict(label=name+'_h2',destination=dest,horizon=2,kind='normal') for name,dest in
        [('civic','civic_plaza'),('subway','subway_delivery'),('campus','campus_delivery')]]
    specs += [dict(label='front_faults',destination='mcdonalds_delivery',horizon=2,kind='front_faults'),
              dict(label='down_fault_abort',destination='mcdonalds_delivery',horizon=2,kind='down_fault_abort')]
    default_only='--default-only' in sys.argv[2:]
    if default_only:
        specs=[s for s in specs if s['horizon']==2]
        specs.sort(key=lambda s:s['label']!='subway_h2')
    (out/'research_protocol.json').write_text(json.dumps(dict(specs=specs,world='worlds/generated/metropolis_seed0.world',
        scope=('Same known map; A* + geometric multi-segment velocity rollout, force/wind excluded. '
        +('Normal4 (four destinations H2)' if default_only else 'Normal6 (four destinations and McH1/H2/H3)')
        +', controlled front recovery1, expected down-loss abort1. No success pooling with development or historical stack.')),indent=2))
    rows=[]
    for spec in specs:
        directory=out/spec['label'];directory.mkdir(parents=True,exist_ok=True)
        env=os.environ.copy();env.update(VALIDATION_DESTINATION=spec['destination'],VALIDATION_ARRIVAL_TOLERANCE='2',
            LOCAL_PLANNER_HORIZON=str(spec['horizon']),LOCAL_PLANNER_CONFIG_JSON='{}',LOCAL_PLANNER_ALGORITHM='velocity_rollout',
            VALIDATION_INJECT_DEPTH_FAILURES='1' if spec['kind']=='front_faults' else '0',
            VALIDATION_DOWN_DEPTH_FAILURE='1' if spec['kind']=='down_fault_abort' else '0')
        print('START '+spec['label'],flush=True)
        saved_exit=directory/'process_exit.json'
        if saved_exit.exists():
            code=json.loads(saved_exit.read_text())['flight_runner_exit_code']
        else:
            with (directory/'runner.log').open('w') as log:
                code=subprocess.run(['bash','eval/run_metropolis_obstacle.sh',str(directory)],env=env,stdout=log,stderr=subprocess.STDOUT).returncode
            saved_exit.write_text(json.dumps(dict(flight_runner_exit_code=code)))
        codes={}
        for key,script in [('mesh','eval/audit_mesh_flight.py'),('motion','eval/audit_motion_continuity.py')]:
            with (directory/(key+'_audit.log')).open('w') as log:
                codes[key]=subprocess.run(['python3',script,str(directory)],stdout=log,stderr=subprocess.STDOUT).returncode
        row=summarize(directory,spec,code,codes['mesh']);row.update(audit_exit_codes=codes)
        motion=json.loads((directory/'motion_continuity.json').read_text()) if (directory/'motion_continuity.json').exists() else {}
        row.update(max_odom_yaw_increment_deg=motion.get('max_odom_yaw_increment_deg'),motion_passed=motion.get('passed',False))
        check=json.loads((directory/'flight_check.json').read_text()) if (directory/'flight_check.json').exists() else {}
        fault=json.loads((directory/'depth_fault_hold.json').read_text()) if (directory/'depth_fault_hold.json').exists() else {}
        if spec['kind']=='down_fault_abort':
            expected=(str(check.get('final_mission')).startswith('ABORTED') and fault.get('passed') and row.get('mesh_surface_clear') and
                row.get('trajectory_collision_samples')==0 and row.get('conservative_primitive_body_clearance_lower_bound_m',-1)>0)
        else:expected=(row.get('strict_passed') and row['motion_passed'] and (spec['kind']=='normal' or fault.get('passed')))
        row.update(expected_outcome_passed=bool(expected),final_mission=check.get('final_mission'),fault_hold_passed=fault.get('passed'))
        rows.append(row);(out/'research_regression.json').write_text(json.dumps(dict(completed=len(rows),planned=len(specs),runs=rows),indent=2))
        print('RESULT '+json.dumps(row),flush=True)
    return 0 if all(r['expected_outcome_passed'] for r in rows) else 1

if __name__=='__main__':raise SystemExit(main())
