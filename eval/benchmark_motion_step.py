"""Reproduce scalar-motion microbenchmark against an explicitly saved source."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from geometric_rollout_planner import motion_step


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('baseline', type=Path)
    args = parser.parse_args()
    spec = importlib.util.spec_from_file_location('saved_motion_baseline', args.baseline)
    baseline = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = baseline
    spec.loader.exec_module(baseline)
    rng = np.random.default_rng(29)
    states = rng.uniform(-1, 1, (1000, 5))
    targets = rng.uniform([0, -1], [8, 1], (1000, 2))
    dts = rng.uniform(.01, .1, 1000)
    error = max(float(np.max(np.abs(baseline.motion_step(s, *t, dt)-motion_step(s, *t, dt))))
                for s, t, dt in zip(states, targets, dts))
    times = {}
    for name, fn in [('baseline', baseline.motion_step), ('current', motion_step)]:
        start = time.perf_counter()
        for _ in range(10):
            for state, target, dt in zip(states, targets, dts):
                fn(state, *target, dt)
        times[name+'_ms'] = (time.perf_counter()-start)*1000
    sources = [args.baseline, ROOT/'geometric_rollout_planner.py']
    print(json.dumps(dict(seed=29, calls=10000, independent_states=1000, max_abs_error=error,
        source_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}, **times)))
    return 0 if error == 0 else 1


if __name__ == '__main__':
    raise SystemExit(main())
