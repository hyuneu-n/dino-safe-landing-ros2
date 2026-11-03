"""Same known-map grid, three destinations, bounded A*/RRT* trials."""
import json,sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from geometric_global_planner import build_grid,astar,rrtstar,prune_and_resample
import numpy as np

def main():
    out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
    manifest=json.loads(Path('worlds/generated/metropolis_seed0.waypoints.json').read_text())
    results=[]
    for name in ('mcdonalds_delivery','civic_plaza','subway_delivery','campus_delivery'):
        spot=next(s for s in manifest['landing_spots'] if s['id']==name)
        start=manifest['start_xy'];goal=(spot['x'],spot['y'])
        grid,meta=build_grid('worlds/generated/metropolis_seed0.world',start,goal)
        for method,seed in [('astar',0)]+[('rrtstar',n) for n in range(3)]:
            before=time.perf_counter()
            path,info=astar(grid,start,goal) if method=='astar' else rrtstar(grid,start,goal,seed=seed,iterations=1200)
            ms=(time.perf_counter()-before)*1000
            safe=path is not None and all(grid.segment_free(a,b) for a,b in zip(path[:-1],path[1:]))
            if path is not None:path=prune_and_resample(path,grid)
            row=dict(destination=name,algorithm=method,seed=seed,planning_ms=ms,segment_safe=safe,
                path_length_m=float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum()) if path is not None else None,
                info=info,grid=meta)
            results.append(row);print(json.dumps(row),flush=True)
            (out/'global_comparison.json').write_text(json.dumps(results,indent=2))
    return 0 if all(r['segment_safe'] for r in results if r['algorithm']=='astar') else 1

if __name__=='__main__':raise SystemExit(main())
