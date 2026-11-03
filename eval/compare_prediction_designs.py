"""Predeclared one-factor comparisons; synthetic choices are not flight trials."""
import argparse
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from geometric_rollout_planner import MotionConfig, plan_rollout
from local_path_planner import PlannerConfig
from eval.validate_planner_parameters import cases, radial_depth, truth_clearance


def configurations():
    base, motion = PlannerConfig(), MotionConfig()
    return [
        ('base_1s_2segments', base, motion),
        ('2s_2segments', base, replace(motion, segment_sec=1.)),
        ('3s_2segments', base, replace(motion, segment_sec=1.5)),
        ('1s_1segment', replace(base, horizon=1), replace(motion, segment_sec=1.)),
        ('1s_3segments', replace(base, horizon=3), replace(motion, segment_sec=1/3)),
        ('goal_weight_half', replace(base, weight_goal=.225), motion),
        ('goal_weight_double', replace(base, weight_goal=.90), motion),
        ('clearance_weight_half', replace(base, weight_clearance=.15), motion),
        ('clearance_weight_double', replace(base, weight_clearance=.60), motion),
        ('heading_weight_half', base, replace(motion, weight_heading=.5)),
        ('heading_weight_double', base, replace(motion, weight_heading=2.)),
    ]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    scenes = list(cases())
    rng = np.random.default_rng(20261012)
    for index in range(80):
        boxes = [(float(rng.uniform(3, 18)), float(rng.uniform(-6, 6)),
                  float(rng.uniform(.5, 4)), float(rng.uniform(.5, 4)))
                 for _ in range(int(rng.integers(1, 4)))]
        scenes.append((f'holdout_{index}', boxes, (30., float(rng.uniform(-10, 10)))))
    prepared = [(label, boxes, goal, radial_depth(boxes)) for label, boxes, goal in scenes]
    configs = configurations()
    protocol = dict(seed=20261012, scenes=len(scenes), initial_speeds=[0., 8.],
        configurations=[dict(name=name, planner=asdict(cfg), motion=asdict(motion))
                        for name, cfg, motion in configs],
        scope='Synthetic 22 authored + 80 previously used holdout scenes, not new unseen holdout; no flight success or optimality claim.',
        criterion='Independent continuous rectangle clearance >=0.45m for selected paths; NO_PATH separate; finite cost minimum.',
        timing='Single-process worker computation on this host, workload shared with flight tests; not sensor-to-actuation latency.')
    (args.output/'protocol.json').write_text(json.dumps(protocol, indent=2))
    rows, summaries = [], []
    for name, cfg, motion in configs:
        for label, boxes, goal, depth in prepared:
            for speed in (0., 8.):
                start = time.perf_counter()
                plan = plan_rollout(depth, goal, cfg, initial=(0., 0., 0., speed, 0.), motion=motion)
                elapsed = (time.perf_counter()-start)*1000
                selected = plan.selected
                clearance = truth_clearance(selected.trajectory_xy, boxes) if selected else math.inf
                minimum = min((c.total_cost for c in plan.candidates), default=math.inf)
                rows.append(dict(configuration=name, case=label, initial_speed=speed,
                    status=plan.status, candidate_count=len(plan.candidates), planning_ms=elapsed,
                    unsafe_selected=bool(selected is not None and clearance < .45),
                    minimum_verified=bool(selected is None or abs(selected.total_cost-minimum) < 1e-10),
                    clearance_m=clearance if math.isfinite(clearance) else None,
                    progress_m=selected.goal_progress_m if selected else None,
                    first_command=list(selected.command) if selected else None))
        current = [row for row in rows if row['configuration'] == name]
        durations = [row['planning_ms'] for row in current]
        good = [row for row in current if row['status'] == 'OK']
        summary = dict(name=name, choices=len(current), unsafe=sum(r['unsafe_selected'] for r in current),
            ok=len(good), no_path=sum(r['status'] == 'NO_PATH' for r in current),
            median_ms=float(np.median(durations)), p95_ms=float(np.percentile(durations, 95)),
            max_ms=max(durations), mean_selected_progress_m=float(np.mean([r['progress_m'] for r in good])) if good else None)
        summaries.append(summary)
        (args.output/'results.json').write_text(json.dumps(dict(protocol=protocol, summaries=summaries, rows=rows), indent=2))
        print(json.dumps(summary), flush=True)
    passed = not any(r['unsafe_selected'] or not r['minimum_verified'] for r in rows)
    print(json.dumps(dict(passed=passed, selections=len(rows))), flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
