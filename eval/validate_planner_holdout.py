#!/usr/bin/env python3
"""Preseeded synthetic holdout after candidate nomination, no retuning here."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from eval.validate_planner_parameters import configurations, evaluate


def main():
    ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);args=ap.parse_args()
    rng=np.random.default_rng(20261011)
    scenes=[]
    for index in range(80):
        boxes=[(float(rng.uniform(3,18)),float(rng.uniform(-6,6)),
                float(rng.uniform(.5,4)),float(rng.uniform(.5,4)))
               for _ in range(int(rng.integers(1,4)))]
        scenes.append((f'holdout_{index:03}',boxes,(30.,float(rng.uniform(-10,10)))))
    rows=[];summaries=[]
    for name,cfg in configurations():
        current=[evaluate(name,cfg,case) for case in scenes]
        rows.extend(current)
        unsafe=[r for r in current if r['unsafe_selected']]
        summaries.append(dict(name=name,trials=len(current),unsafe_selections=len(unsafe),
                              safe_selections=sum(r['status']=='OK' and not r['unsafe_selected'] for r in current),
                              held_count=sum(r['status']!='OK' for r in current),
                              first_unsafe=unsafe[:3]))
        print(json.dumps(summaries[-1]),flush=True)
    args.output.mkdir(parents=True,exist_ok=True)
    result=dict(seed=20261011,scope='80 synthetic radial-depth geometry holdout cases per configuration, NOT real sensor/flight trials.',
                case_definitions=[dict(name=s[0],boxes=s[1],goal=s[2]) for s in scenes],configurations=summaries,records=rows)
    (args.output/'parameter_holdout.json').write_text(json.dumps(result,indent=2))


if __name__=='__main__':main()
