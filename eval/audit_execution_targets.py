"""Compare logged next-tick previews with actual ROS pose commands; no replay."""
import json,sys
from pathlib import Path
import numpy as np

def audit(samples,guard_records=()):
    commands=np.asarray([[c[6],c[1],c[2]] for c in samples.get('commands',[])],float)
    if len(commands):commands=commands[np.argsort(commands[:,0],kind='stable')]
    errors=[];missing=0;eligible=0;guarded=0
    for _,plan in samples['plans']:
        if plan.get('algorithm')!='velocity_rollout' or plan.get('status')!='OK':continue
        eligible+=1
        if not len(commands):missing+=1;continue
        timestamp=plan['controller_wall_s']
        start=np.searchsorted(commands[:,0],timestamp-1e-6)
        end=np.searchsorted(commands[:,0],timestamp+.15,side='right')
        if start==end:missing+=1;continue
        error=float(np.linalg.norm(commands[start:end,1:]-plan['execution_target_world'],axis=1).min())
        errors.append(error)
        if error>1e-6:
            guarded+=int(any(0<=g['t']-timestamp<=.15 and
                np.linalg.norm(commands[start:end,1:]-g['position'][:2],axis=1).min()<=1e-6
                for g in guard_records if g.get('status')=='EXECUTION_GUARD_STOP'))
    matched=sum(e<=1e-6 for e in errors)
    return dict(eligible_previews=eligible,matched_actual_pose_commands=matched,
        unmatched_previews=len(errors)-matched,missing_command_window=missing,
        execution_guard_stops_verified=guarded,unexplained_unmatched_previews=len(errors)-matched-guarded,
        maximum_nearest_command_xy_error_m=max(errors) if errors else None,
        tolerance_m=1e-6,command_window_sec=.15,
        scope='ROS /mission/setpoint XY vs next-tick preview, not milestone1; gated/stopped previews and transport loss remain unmatched. Actual odom clearance is audited separately.')

def main():
    directory=Path(sys.argv[1])
    path=directory/'planner.jsonl'
    guards=[json.loads(row) for row in path.read_text().splitlines()] if path.exists() else []
    result=audit(json.loads((directory/'flight_samples.json').read_text()),guards)
    (directory/'execution_targets.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))

if __name__=='__main__':main()
