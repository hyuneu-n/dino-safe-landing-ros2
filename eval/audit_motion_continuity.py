"""Measured odom yaw continuity and explicit commanded-motion limits."""
import json,math,sys
from pathlib import Path
import numpy as np

def main():
    out=Path(sys.argv[1]);samples=json.loads((out/'flight_samples.json').read_text())
    observations=samples.get('orientations',[])
    pairs=[(a,b) for a,b in zip(observations[:-1],observations[1:]) if a[2].startswith('CRUISE') and b[2].startswith('CRUISE')]
    increments=[abs(math.degrees(math.atan2(math.sin(b[1]-a[1]),math.cos(b[1]-a[1])))) for a,b in pairs]
    plans=[d for _,d in samples['plans'] if d.get('status')=='OK' and d.get('algorithm')=='velocity_rollout']
    rate=[abs(math.degrees(d['current_yaw_rate_rps'])) for d in plans]
    # Server odom may merge command updates. This is a measured display jump
    # criterion (5deg/sample), NOT a physical yaw acceleration certification.
    result=dict(passed=bool(len(increments)>50 and plans and max(increments)<=5. and max(rate)<=60.00001),
        cruise_orientation_pairs=len(pairs),max_odom_yaw_increment_deg=max(increments) if increments else None,
        p95_odom_yaw_increment_deg=float(np.percentile(increments,95)) if increments else None,
        commanded_yaw_rate_max_deg_s=max(rate) if rate else None,rollout_plan_count=len(plans),
        predicted_segments=sorted(set(p['horizon'] for p in plans)),
        horizon_sec=sorted(set(p['prediction_horizon_sec'] for p in plans)),
        scope='Actual Gazebo odom and logged command states; irregular callback timing, normal cruise and stop events included; no force/wind model. 5deg visual-jump policy, not optimum.')
    (out/'motion_continuity.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result));return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
