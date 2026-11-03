"""Compare actual odometry continuity; stops are measurements, not all errors."""
import argparse
import json
import math
from pathlib import Path

import numpy as np


def describe(values):
    return dict(count=len(values), median=float(np.median(values)),
                p95=float(np.percentile(values, 95)), maximum=max(values)) if values else dict(count=0)


def summarize(directory):
    samples = json.loads((directory/'flight_samples.json').read_text())
    positions = samples['positions']
    orientations = samples.get('orientations', [])
    # Odom and orientation are saved together by the evidence subscriber.
    cruise = [(p, o) for p, o in zip(positions, orientations) if o[2].startswith('CRUISE')]
    speeds, intervals, jumps = [], [], []
    stationary_runs = []
    hold_start = None
    hold_reasons = set()
    stop_time = 0.
    for (a, oa), (b, ob) in zip(cruise, cruise[1:]):
        dt = b[0]-a[0]
        if dt <= 0:
            continue
        v = math.dist(a[1:3], b[1:3])/dt
        speeds.append(v)
        intervals.append(dt)
        jumps.append(abs(math.degrees(math.atan2(math.sin(ob[1]-oa[1]), math.cos(ob[1]-oa[1])))))
        if v < .05:
            stop_time += dt
        stationary = (math.dist(a[1:], b[1:]) < .001 and
                      abs(math.atan2(math.sin(ob[1]-oa[1]), math.cos(ob[1]-oa[1]))) < 1e-4)
        if stationary:
            if hold_start is None:
                hold_start = a[0]
            hold_reasons.update((oa[2], ob[2]))
        elif hold_start is not None:
            stationary_runs.append(dict(duration_s=a[0]-hold_start, reasons=sorted(hold_reasons)))
            hold_start, hold_reasons = None, set()
    if hold_start is not None:
        stationary_runs.append(dict(duration_s=cruise[-1][0][0]-hold_start, reasons=sorted(hold_reasons)))
    plans = [p for _, p in samples['plans']]
    result = dict(scope='Actual odom XY displacement / observer wall dt, not aerodynamic airspeed. Cruise includes safety holds and in-place turns.',
        cruise_odom_pairs=len(speeds), odom_wall_interval_s=describe(intervals),
        observed_xy_speed_wall_mps=describe(speeds), yaw_increment_deg=describe(jumps),
        cruise_low_translation_wall_s=stop_time,
        stationary_definition='XY/Z displacement <0.001m and yaw change <0.0001rad; long event threshold 0.15 wall seconds. Distinguish odom oversampling from actual holds.',
        stationary_events_ge_150ms=[r for r in stationary_runs if r['duration_s'] >= .15],
        status_counts={s:sum(p.get('status') == s for p in plans) for s in sorted({p.get('status', 'UNKNOWN') for p in plans})})
    path = directory/'control.jsonl'
    if path.exists():
        events = [json.loads(line) for line in path.read_text().splitlines()]
        commands = [e for e in events if e['event'] == 'COMMAND']
        ticks = [e for e in events if e['event'] == 'TICK']
        acknowledgements = {e['sequence']: e for e in events if e['event'] == 'COMMAND_ACK'}
        ack_ms = [(acknowledgements[e['sequence']]['wall']-e['wall'])*1000
                  for e in commands if e['sequence'] in acknowledgements]
        odom = [e for e in events if e['event'] == 'ODOM' and e['state'] == 'CRUISE']
        sim_speeds = [math.dist(a['pose'][:2], b['pose'][:2])/(b['stamp']-a['stamp'])
                      for a, b in zip(odom, odom[1:]) if b['stamp'] > a['stamp']]
        result.update(control_events=len(events), commands=len(commands),
            command_ack_ms=describe(ack_ms), command_failures=sum(not e['success'] for e in acknowledgements.values()),
            command_unacknowledged=sum(e['sequence'] not in acknowledgements for e in commands),
            integration_dt_s=describe([e['dt'] for e in ticks]),
            tick_compute_ms=describe([e['elapsed_ms'] for e in ticks]),
            measured_xy_speed_sim_mps=describe(sim_speeds),
            gate_counts={event:sum(e['event'] == event for e in events) for event in ('WAIT_SERVICE', 'WAIT_ODOM', 'STALE_ODOM')})
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    result = summarize(args.directory)
    (args.directory/'control_audit.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result))


if __name__ == '__main__':
    main()
