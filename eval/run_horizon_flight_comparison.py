"""Run final-source H1/H3 flights on the original four city destinations.

This is a bounded comparison, not a claim of horizon optimality. Keep every
trial and its audits; never retry a failure into a passing result.
"""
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


def save(path, data):
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(data, indent=2))
    tmp.replace(path)


def execute(command, logfile, env):
    with logfile.open('w') as log:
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
    specs = [dict(label=f'{name}_h{h}', destination=destination,
                  horizon=h, kind='horizon_screen', ahead=22)
             for h in (1, 3) for name, destination in DESTINATIONS]
    protocol = dict(
        frozen_sha256=frozen,
        world='worlds/generated/metropolis_seed0.world',
        destination_specs=DESTINATIONS,
        trials=specs,
        fixed=dict(algorithm='velocity_rollout', obstacle_ahead_m=22,
                   obstacle_lateral_m=0, arrival_tolerance_m=2,
                   segment_sec=0.5, control_hz=30,
                   motion_config_json='{}', local_planner_config_json='{}'),
        comparison='H1 and H3 each receive one flight per existing destination. H2 reference is final_v2 with three repeats per destination. Screening only; not randomized, repeated H1/H3, or proof of an optimal horizon.')
    save(out/'protocol.json', protocol)
    rows = []
    save(out/'results.json', dict(completed=0, planned=len(specs), runs=rows))

    for spec in specs:
        if hashes() != frozen:
            raise SystemExit('Frozen source/map mismatch; no further trials started.')
        directory = out/spec['label']
        directory.mkdir()
        env = os.environ.copy()
        env.update(
            LOCAL_PLANNER_ALGORITHM='velocity_rollout',
            LOCAL_PLANNER_HORIZON=str(spec['horizon']),
            LOCAL_PLANNER_CONFIG_JSON='{}', MOTION_CONFIG_JSON='{}',
            CONTROL_LOG=str(directory/'control.jsonl'),
            VALIDATION_DESTINATION=spec['destination'],
            VALIDATION_ARRIVAL_TOLERANCE='2',
            VALIDATION_OBSTACLE_AHEAD=str(spec['ahead']),
            VALIDATION_OBSTACLE_LATERAL='0',
            VALIDATION_INJECT_DEPTH_FAILURES='0',
            VALIDATION_DOWN_DEPTH_FAILURE='0')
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
        control_path = directory/'control_audit.json'
        control = json.loads(control_path.read_text()) if control_path.exists() else {}
        motion_path = directory/'motion_continuity.json'
        motion = json.loads(motion_path.read_text()) if motion_path.exists() else {}
        row['flight_check_passed'] = check.get('passed') is True
        row['motion_continuity_passed'] = motion.get('passed') is True
        row['command_failures'] = control.get('command_failures', 1)
        row['comparison_trial_passed'] = bool(
            row.get('strict_passed') and row['flight_check_passed'] and
            row['motion_continuity_passed'] and
            audit_codes.get('motion') == 0 and audit_codes.get('control') == 0 and
            row['command_failures'] == 0 and row.get('trajectory_collision_samples') == 0)
        rows.append(row)
        ledger = dict(completed=len(rows), planned=len(specs),
                      expected_passes=sum(x['comparison_trial_passed'] for x in rows),
                      runs=rows)
        save(out/'results.json', ledger)
        print('RESULT '+json.dumps(row), flush=True)

    unchanged = hashes() == frozen
    result = json.loads((out/'results.json').read_text())
    result['source_and_map_unchanged'] = unchanged
    save(out/'results.json', result)
    return 0 if unchanged and len(rows) == len(specs) and all(
        row['comparison_trial_passed'] for row in rows) else 1


if __name__ == '__main__':
    raise SystemExit(main())
