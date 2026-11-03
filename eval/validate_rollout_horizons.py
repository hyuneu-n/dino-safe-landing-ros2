"""H1/H2/H3 paired geometric selections and independent curve clearance truth."""
import json,sys,time,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from geometric_rollout_planner import plan_rollout
from local_path_planner import PlannerConfig
from eval.validate_planner_parameters import cases,radial_depth,truth_clearance

def main():
    out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
    scenes=list(cases());rng=np.random.default_rng(20261012)
    for index in range(80):
        boxes=[(float(rng.uniform(3,18)),float(rng.uniform(-6,6)),float(rng.uniform(.5,4)),float(rng.uniform(.5,4))) for _ in range(int(rng.integers(1,4)))]
        scenes.append((f'holdout_{index}',boxes,(30.,float(rng.uniform(-10,10)))))
    rows=[]
    for horizon in (1,2,3):
        for label,boxes,goal in scenes:
            for speed in (0.,8.):
                before=time.perf_counter();p=plan_rollout(radial_depth(boxes),goal,PlannerConfig(horizon=horizon),initial=(0.,0.,0.,speed,0.))
                ms=(time.perf_counter()-before)*1000
                clear=truth_clearance(p.selected.trajectory_xy,boxes) if p.selected is not None else math.inf
                valid=[c.total_cost for c in p.candidates if math.isfinite(c.total_cost)]
                rows.append(dict(horizon=horizon,case=label,initial_speed=speed,status=p.status,planning_ms=ms,
                    unsafe_selected=bool(clear<.45),clearance_m=clear if math.isfinite(clear) else None,
                    selected_progress_m=p.selected.goal_progress_m if p.selected else None,
                    moving=bool(p.selected is not None and p.selected.command[0]>0),
                    finite_minimum_verified=bool(p.selected is None or abs(p.selected.total_cost-min(valid))<1e-10),
                    first_command=list(p.selected.command) if p.selected else None))
        r=[x for x in rows if x['horizon']==horizon]
        print(json.dumps(dict(horizon=horizon,trials=len(r),unsafe=sum(x['unsafe_selected'] for x in r),
            moving=sum(x['moving'] for x in r),held=sum(x['status']!='OK' for x in r),
            planning_ms_median=float(np.median([x['planning_ms'] for x in r])))),flush=True)
    result=dict(seed=20261012,rows=rows,passed=not any(r['unsafe_selected'] or not r['finite_minimum_verified'] for r in rows),
        scope='Paired synthetic geometry, 22 authored +80 holdout scenes; each initial speed0/8. Not flight success or global optimum.')
    (out/'rollout_horizons.json').write_text(json.dumps(result,indent=2))
    return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
