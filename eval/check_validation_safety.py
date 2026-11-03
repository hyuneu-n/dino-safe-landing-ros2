#!/usr/bin/env python3
"""A failing safety gate must exit nonzero, even when data collection succeeded."""
import argparse
import json
from pathlib import Path


def main():
    ap=argparse.ArgumentParser();ap.add_argument('directory',type=Path);args=ap.parse_args()
    sweep=json.loads((args.directory/'parameter_sweep.json').read_text())
    holdout=json.loads((args.directory/'parameter_holdout.json').read_text())
    records=sweep['records']+holdout['records']+sweep['adversarial']
    failures=[r for r in records if r['unsafe_selected']]
    result=dict(passed=not failures,exit_code=1 if failures else 0,
                evaluated_path_selections=len(records),unsafe_selections=len(failures),
                failures=failures,
                criterion='No selected synthetic path intersects independent 0.45m envelope truth, including sensor-failure inputs.',
                scope='Synthetic path safety check, NOT real end-to-end flight.')
    (args.directory/'safety_gate.json').write_text(json.dumps(result,indent=2))
    print(f"SAFETY_GATE passed={result['passed']} unsafe={len(failures)}/{len(records)} exit={result['exit_code']}")
    for row in failures:
        print(f"FAIL {row['case']}: status={row['status']}, truth_surface_clearance={row['truth_clearance_m']:.3f}m")
    return result['exit_code']


if __name__=='__main__':raise SystemExit(main())
