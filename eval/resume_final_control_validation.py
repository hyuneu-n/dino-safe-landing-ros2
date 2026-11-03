"""Resume only unrun frozen trials; retain and validate prior evidence."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from eval.run_city_parameter_validation import summarize
from eval.run_final_control_validation import hashes, SOURCES


def save(path, data):
    temp = path.with_suffix(path.suffix + '.tmp')
    temp.write_text(json.dumps(data, indent=2))
    temp.replace(path)


def run(command, log_path, env=None):
    with log_path.open('w') as log:
        return subprocess.run(command, cwd=ROOT, env=env, stdout=log,
                              stderr=subprocess.STDOUT).returncode


def main():
    parser = argparse.ArgumentParser(description='Resume only the unrun trials in a frozen final_v2 protocol.')
    parser.add_argument('output', type=Path, help='Existing final_v2 output directory')
    out = parser.parse_args().output.resolve()
    protocol_path, results_path = out/'protocol.json', out/'results.json'
    protocol, results = json.loads(protocol_path.read_text()), json.loads(results_path.read_text())
    frozen = protocol['frozen_sha256']
    if hashes() != frozen:
        raise SystemExit('Frozen source/map mismatch. No trial started.')
    if results['completed'] != len(results['runs']) or results['planned'] != len(protocol['specs']):
        raise SystemExit('Inconsistent prior result ledger. No trial started.')
    if not all(row.get('expected_outcome_passed') for row in results['runs']):
        raise SystemExit('Prior ledger contains a failed/unresolved trial. Audit it first.')
    completed = {row['label'] for row in results['runs']}
    specs = [spec for spec in protocol['specs'] if spec['label'] not in completed]
    print(f'RESUME completed={len(completed)} remaining={len(specs)} planned={len(protocol["specs"])}', flush=True)

    for spec in specs:
        if hashes() != frozen:
            raise SystemExit('Frozen source/map changed. Validation halted.')
        directory = out/spec['label']
        directory.mkdir()
        env = os.environ.copy()
        env.update(LOCAL_PLANNER_ALGORITHM='velocity_rollout', LOCAL_PLANNER_HORIZON='2',
            LOCAL_PLANNER_CONFIG_JSON='{}', MOTION_CONFIG_JSON='{}',
            CONTROL_LOG=str(directory/'control.jsonl'),
            VALIDATION_DESTINATION=spec['destination'], VALIDATION_ARRIVAL_TOLERANCE='2',
            VALIDATION_OBSTACLE_AHEAD=str(spec['ahead']), VALIDATION_OBSTACLE_LATERAL='0',
            VALIDATION_INJECT_DEPTH_FAILURES='1' if spec['kind']=='front_faults' else '0',
            VALIDATION_DOWN_DEPTH_FAILURE='1' if spec['kind']=='down_fault_abort' else '0')
        print('START '+spec['label'], flush=True)
        code = run(['bash','eval/run_metropolis_obstacle.sh',str(directory)],directory/'runner.log',env)
        (directory/'process_exit.json').write_text(json.dumps(dict(flight_runner_exit_code=code)))
        audit_codes={}
        if (directory/'flight_samples.json').exists():
            for name,script in [('mesh','audit_mesh_flight.py'),('motion','audit_motion_continuity.py'),
                                ('control','audit_control_feedback.py')]:
                audit_codes[name]=run([sys.executable,'eval/'+script,str(directory)],directory/(name+'_audit.log'))
        row=dict(**spec,exit_code=code,audit_exit_codes=audit_codes)
        if (directory/'run_result.json').exists():
            row.update(summarize(directory,spec,code,audit_codes.get('mesh')))
        check=json.loads((directory/'flight_check.json').read_text()) if (directory/'flight_check.json').exists() else {}
        fault=json.loads((directory/'depth_fault_hold.json').read_text()) if (directory/'depth_fault_hold.json').exists() else {}
        control=json.loads((directory/'control_audit.json').read_text()) if (directory/'control_audit.json').exists() else {}
        basic=(row.get('mesh_surface_clear') and row.get('trajectory_collision_samples')==0 and
            row.get('conservative_primitive_body_clearance_lower_bound_m',-1)>0 and
            audit_codes.get('motion')==0 and audit_codes.get('control')==0 and
            control.get('command_failures',1)==0)
        if spec['kind']=='down_fault_abort':
            passed=basic and str(check.get('final_mission')).startswith('ABORTED') and fault.get('passed')
        else:
            passed=basic and row.get('strict_passed') and (spec['kind']!='front_faults' or fault.get('passed'))
        row.update(expected_outcome_passed=bool(passed),final_mission=check.get('final_mission'),
                   fault_hold_passed=fault.get('passed'))
        results['runs'].append(row)
        results['completed']=len(results['runs'])
        results['expected_passes']=sum(r.get('expected_outcome_passed',False) for r in results['runs'])
        save(results_path,results)
        print('RESULT '+json.dumps(row),flush=True)
    return 0 if hashes()==frozen and results['completed']==results['planned'] and all(
        r.get('expected_outcome_passed') for r in results['runs']) else 1


if __name__=='__main__':
    raise SystemExit(main())
