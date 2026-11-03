"""Frozen, serial city flights. Preserve every failure; never silently retry."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from eval.run_city_parameter_validation import summarize

SOURCES = ('mission_controller.py', 'motion_feedback.py', 'geometric_rollout_planner.py',
           'local_path_planner.py', 'geometric_global_planner.py', 'landing_detector.py',
           'landing_geometry.py', 'landing_policy.py', 'landing_surface_policy.py',
           'eval/run_metropolis_obstacle.sh', 'eval/check_dynamic_obstacle.py')
WORLD = 'worlds/generated/metropolis_seed0.world'


def hashes():
    return {name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in (*SOURCES, WORLD)}


def execute(command, logfile, env=None):
    with logfile.open('w') as log:
        return subprocess.run(command, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT).returncode


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--repeat', type=int, default=3)
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error('repeat must be positive')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    protocol_path = out/'protocol.json'
    if protocol_path.exists():
        raise SystemExit('Use a new output directory; previous trials are never overwritten')
    frozen = hashes()
    destinations = [('subway', 'subway_delivery'), ('mcdonalds', 'mcdonalds_delivery'),
                    ('civic', 'civic_plaza'), ('campus', 'campus_delivery')]
    specs = [dict(label=f'{name}_{trial+1}', destination=dest, kind='normal', ahead=22)
             for trial in range(args.repeat) for name, dest in destinations]
    specs.extend(dict(label=f'obstacle_{ahead}', destination='mcdonalds_delivery',
                      kind='obstacle', ahead=ahead) for ahead in (18, 22, 26))
    specs.extend(dict(label=kind, destination='mcdonalds_delivery', kind=kind, ahead=22)
                 for kind in ('front_faults', 'down_fault_abort'))
    protocol = dict(created_wall=time.time(), frozen_sha256=frozen, specs=specs,
        configured_max_speed_mps=8, segment_sec=.5, segments=2, prediction_sec=1.,
        nominal_control_hz=30, nominal_replan_sec=.25, arrival_tolerance_m=2.,
        scope='All routes use the original metropolis with one static obstacle spawned in flight. Normal trials repeat identical start/route conditions; no arbitrary-location or moving-object guarantee.',
        acceptance='Measured arrival <=2m, positive conservative primitive body clearance, no audited primitive/mesh surface overlap; motion jump <=5deg/odom record. Fault abort separately expected, never arrival success.')
    protocol_path.write_text(json.dumps(protocol, indent=2))
    rows = []
    for spec in specs:
        if hashes() != frozen:
            raise SystemExit('Sources/map changed: frozen final validation halted, do not pool versions')
        directory = out/spec['label']
        directory.mkdir()
        env = os.environ.copy()
        env.update(LOCAL_PLANNER_ALGORITHM='velocity_rollout', LOCAL_PLANNER_HORIZON='2',
            LOCAL_PLANNER_CONFIG_JSON='{}', MOTION_CONFIG_JSON='{}',
            CONTROL_LOG=str(directory/'control.jsonl'),
            VALIDATION_DESTINATION=spec['destination'], VALIDATION_ARRIVAL_TOLERANCE='2',
            VALIDATION_OBSTACLE_AHEAD=str(spec['ahead']), VALIDATION_OBSTACLE_LATERAL='0',
            VALIDATION_INJECT_DEPTH_FAILURES='1' if spec['kind'] == 'front_faults' else '0',
            VALIDATION_DOWN_DEPTH_FAILURE='1' if spec['kind'] == 'down_fault_abort' else '0')
        print('START '+spec['label'], flush=True)
        code = execute(['bash', 'eval/run_metropolis_obstacle.sh', str(directory)], directory/'runner.log', env)
        (directory/'process_exit.json').write_text(json.dumps(dict(flight_runner_exit_code=code)))
        audit_codes = {}
        if (directory/'flight_samples.json').exists():
            for name, script in [('mesh', 'audit_mesh_flight.py'), ('motion', 'audit_motion_continuity.py'),
                                 ('control', 'audit_control_feedback.py')]:
                audit_codes[name] = execute([sys.executable, 'eval/'+script, str(directory)], directory/(name+'_audit.log'))
        row = dict(**spec, exit_code=code, audit_exit_codes=audit_codes)
        if (directory/'run_result.json').exists():
            row.update(summarize(directory, spec, code, audit_codes.get('mesh')))
        check = json.loads((directory/'flight_check.json').read_text()) if (directory/'flight_check.json').exists() else {}
        fault = json.loads((directory/'depth_fault_hold.json').read_text()) if (directory/'depth_fault_hold.json').exists() else {}
        control = json.loads((directory/'control_audit.json').read_text()) if (directory/'control_audit.json').exists() else {}
        basic = (row.get('mesh_surface_clear') and row.get('trajectory_collision_samples') == 0 and
                 row.get('conservative_primitive_body_clearance_lower_bound_m', -1) > 0 and
                 audit_codes.get('motion') == 0 and audit_codes.get('control') == 0 and
                 control.get('command_failures', 1) == 0)
        if spec['kind'] == 'down_fault_abort':
            passed = basic and str(check.get('final_mission')).startswith('ABORTED') and fault.get('passed')
        else:
            passed = basic and row.get('strict_passed') and (spec['kind'] != 'front_faults' or fault.get('passed'))
        row.update(expected_outcome_passed=bool(passed), final_mission=check.get('final_mission'),
                   fault_hold_passed=fault.get('passed'))
        rows.append(row)
        (out/'results.json').write_text(json.dumps(dict(protocol=protocol, completed=len(rows),
            planned=len(specs), expected_passes=sum(r['expected_outcome_passed'] for r in rows), runs=rows), indent=2))
        print('RESULT '+json.dumps(row), flush=True)
    unchanged = hashes() == frozen
    return 0 if unchanged and all(r['expected_outcome_passed'] for r in rows) else 1


if __name__ == '__main__':
    raise SystemExit(main())
