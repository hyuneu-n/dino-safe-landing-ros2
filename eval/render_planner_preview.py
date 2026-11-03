#!/usr/bin/env python3
"""Select and render actual recorded evidence frames for visual review."""
import argparse
import json
from pathlib import Path
from PIL import Image
from record_planner_delivery import render

p=argparse.ArgumentParser();p.add_argument('directory',type=Path);args=p.parse_args()
frames=json.loads((args.directory/'frame_samples.json').read_text())
meta=json.loads((args.directory/'metropolis_planning_evidence.json').read_text())
turn=next((f for f in frames if f['mission'].startswith('CRUISE') and
           any(abs(x)>0 for x in f['planning'].get('selected_steering_deg') or [])),frames[len(frames)//10])
choices={'review_turn':turn,'review_city':frames[len(frames)//3], 'review_landed':frames[-1]}
for name,f in choices.items():
    with Image.open(args.directory/'native_frames'/f['file']) as source:
        render(source,f,meta['native_wall_fps'],f['wall']-frames[0]['wall']).save(args.directory/(name+'.png'))
print('Rendered turn, city and landed previews')
