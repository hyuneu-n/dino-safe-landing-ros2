"""Complete matched H1 confirmation trials after the four-route screen."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from eval.run_city_parameter_validation import summarize
from eval.run_final_control_validation import hashes

DESTINATIONS = (
    ('subway', 'subway_delivery'),
    ('mcdonalds', 'mcdonalds_delivery'),
    ('civic', 'civic_plaza'),
    ('campus', 'campus_delivery'),
)


def save(path, value):
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(value, indent=2))
    tmp.replace(path)


def execute(command, log_path, env):
    with log_path.open('w') as log:
        return subprocess.run(command, cwd=ROOT, env=env, stdout=log,
                              stderr=subprocess.STDOUT).returncode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New, empty output directory')
    args = parser.parse_args()
    out = args.output.resolve()
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f'Output directory is not empty: {out}')
    out.mkdir(parents=True, exist_ok=True)
    frozen = hashes()
    specs = [dict(label=f'{name}_{trial}', destination=dest, kind='normal', ahead=22,
                  horizon=1)
             for trial in (2, 3) for name, dest in DESTINATIONS]
    specs.extend(dict(label=f'obstacle_{ahead}', destination='mcdonalds_delivery',
                      kind='obstacle', ahead=ahead, horizon=1)
                 for ahead in (18, 22, 26))
    specs.extend(dict(label=kind, destination='mcdonalds_delivery', kind=kind,
                      ahead=22, horizon=1)
                 for kind in ('front_faults', 'down_fault_abort'))
    protocol = dict(
        frozen_sha256=frozen,
        world='worlds/generated/metropolis_seed0.world',
        trials=specs,
        fixed=dict(algorithm='velocity_rollout', horizon=1, segment_sec=0.5,
                   replan_sec=0.25, control_hz=30, arrival_tolerance_m=2,
                   motion_config_json='{}', local_planner_config_json='{}'),
        scope='Second and third normal repeats, all three specified obstacle distances, and front/down sensor faults. Four prior H1 screen flights are separate artifacts and are joined only in the comparison report.')
    save(out/'protocol.json', protocol)
    rows = []
    save(out/'results.json', dict(completed=0, planned=len(specs),
                                  expected_passes=0, runs=rows))

    for spec in specs:
        if hashes() != frozen:
            raise SystemExit('Frozen source/map mismatch; remaining trials not started.')
        directory = out/spec['label']
        directory.mkdir()
        env = os.environ.copy()
        env.update(
            LOCAL_PLANNER_ALGORITHM='velocity_rollout',
            LOCAL_PLANNER_HORIZON='1',
            LOCAL_PLANNER_CONFIG_JSON='{}', MOTION_CONFIG_JSON='{}',
            CONTROL_LOG=str(directory/'control.jsonl'),
            VALIDATION_DESTINATION=spec['destination'],
            VALIDATION_ARRIVAL_TOLERANCE='2',
            VALIDATION_OBSTACLE_AHEAD=str(spec['ahead']),
            VALIDATION_OBSTACLE_LATERAL='0',
            VALIDATION_INJECT_DEPTH_FAILURES='1' if spec['kind']=='front_faults' else '0',
            VALIDATION_DOWN_DEPTH_FAILURE='1' if spec['kind']=='down_fault_abort' else '0')
        print('START '+spec['label'], flush=True)
        code = execute(['bash', 'eval/run_metropolis_obstacle.sh', str(directory)],
                       directory/'runner.log', env)
        (directory/'process_exit.json').write_text(
            json.dumps(dict(flight_runner_exit_code=code)))
        audit_codes = {}
        if (directory/'flight_samples.json').exists():
            for name, script in (
                ('mesh', 'audit_mesh_flight.py'),
                ('motion', 'audit_motion_continuity.py'),
                ('control', 'audit_control_feedback.py')):
                audit_codes[name] = execute(
                    [sys.executable, 'eval/'+script, str(directory)],
                    directory/(name+'_audit.log'), env)
        row = dict(**spec, exit_code=code, audit_exit_codes=audit_codes)
        if (directory/'run_result.json').exists():
            row.update(summarize(directory, spec, code, audit_codes.get('mesh')))
        check_path = directory/'flight_check.json'
        check = json.loads(check_path.read_text()) if check_path.exists() else {}
        fault_path = directory/'depth_fault_hold.json'
        fault = json.loads(fault_path.read_text()) if fault_path.exists() else {}
        control_path = directory/'control_audit.json'
        control = json.loads(control_path.read_text()) if control_path.exists() else {}
        motion_path = directory/'motion_continuity.json'
        motion = json.loads(motion_path.read_text()) if motion_path.exists() else {}
        basic = bool(row.get('mesh_surface_clear') and
                     row.get('trajectory_collision_samples') == 0 and
                     row.get('conservative_primitive_body_clearance_lower_bound_m', -1) > 0 and
                     audit_codes.get('motion') == 0 and audit_codes.get('control') == 0 and
                     control.get('command_failures', 1) == 0 and
                     motion.get('passed') is True)
        if spec['kind'] == 'down_fault_abort':
            passed = (basic and str(check.get('final_mission', '')).startswith('ABORTED')
                      and fault.get('passed') is True)
        else:
            passed = (basic and row.get('strict_passed') and
                      (spec['kind'] != 'front_faults' or fault.get('passed') is True))
        row.update(expected_outcome_passed=bool(passed),
                   final_mission=check.get('final_mission'),
                   goal_distance_m=check.get('goal_distance_m'),
                   fault_hold_passed=fault.get('passed'),
                   max_odom_yaw_increment_deg=motion.get('max_odom_yaw_increment_deg'),
                   plan_ms_p95=(json.loads((directory/'planner_summary.json').read_text()).get('plan_ms_p95')
                                if (directory/'planner_summary.json').exists() else None))
        rows.append(row)
        ledger = dict(completed=len(rows), planned=len(specs),
                      expected_passes=sum(x['expected_outcome_passed'] for x in rows), runs=rows)
        save(out/'results.json', ledger)
        print('RESULT '+json.dumps(row), flush=True)

    unchanged = hashes() == frozen
    result = json.loads((out/'results.json').read_text())
    result['source_and_map_unchanged'] = unchanged
    save(out/'results.json', result)
    return 0 if unchanged and len(rows) == len(specs) and all(
        row['expected_outcome_passed'] for row in rows) else 1


if __name__ == '__main__':
    raise SystemExit(main())
