#!/usr/bin/env python3
"""Reaudit saved odometry including endpoints; preserve original measurements."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from eval.audit_full_flight import audit


def main():
    ap=argparse.ArgumentParser();ap.add_argument('directory',type=Path);args=ap.parse_args()
    specs=json.loads((args.directory/'protocol.json').read_text())['specs']
    rows=[]
    for spec in specs:
        directory=args.directory/spec['label']
        data=json.loads((directory/'flight_samples.json').read_text())
        result=audit(data['positions'],directory/'audit_world.world')
        (directory/'full_flight_audit_with_endpoint.json').write_text(json.dumps(result,indent=2))
        original=json.loads((directory/'run_result.json').read_text())
        flight=json.loads((directory/'flight_check.json').read_text())
        derived={**original,'overall_passed':bool(flight['passed'] and result['collision_free']),
                 'trajectory_collision_samples':result['collision_samples'],
                 'trajectory_sample_count':result['sample_count'],
                 'minimum_horizontal_surface_clearance_m':result['minimum_surface_clearance_m'],
                 'source_files':['flight_check.json','full_flight_audit_with_endpoint.json']}
        (directory/'run_result_with_endpoint.json').write_text(json.dumps(derived,indent=2))
        rows.append(dict(label=spec['label'],collision_free=result['collision_free'],samples=result['sample_count'],
                         collision_samples=result['collision_samples']))
        print(json.dumps(rows[-1]),flush=True)
    (args.directory/'endpoint_audit_summary.json').write_text(json.dumps(rows,indent=2))
    return 0 if all(r['collision_free'] for r in rows) else 1


if __name__=='__main__':raise SystemExit(main())
