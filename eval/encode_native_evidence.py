#!/usr/bin/env python3
"""Preserve every captured frame and real capture-time spacing (VFR MP4)."""
import argparse
import json
import subprocess
from pathlib import Path
from PIL import Image
from record_planner_delivery import render

p=argparse.ArgumentParser();p.add_argument('directory',type=Path);p.add_argument('--reuse',action='store_true');p.add_argument('--ffmpeg',default='ffmpeg');args=p.parse_args()
frames=json.loads((args.directory/'frame_samples.json').read_text())
metadata=json.loads((args.directory/'metropolis_planning_evidence.json').read_text())
folder=args.directory/'annotated_native_frames';folder.mkdir(exist_ok=True)
rows=['ffconcat version 1.0']
for i,f in enumerate(frames):
    name=f'{i:06d}.jpg'
    if not args.reuse or not (folder/name).exists():
        with Image.open(args.directory/'native_frames'/f['file']) as source:
            render(source,f,metadata['native_wall_fps'],f['wall']-frames[0]['wall']).save(folder/name,'JPEG',quality=95)
    rows.append(f"file annotated_native_frames/{name}")
    rows.append('option framerate 100')
    interval=frames[i+1]['stamp']-f['stamp'] if i+1<len(frames) else 1/metadata['native_stamp_fps']
    rows.append(f'duration {interval:.9f}')
concat=args.directory/'native_timing.ffconcat';concat.write_text('\n'.join(rows)+'\n')
out=args.directory/'metropolis_planning_evidence_native.mp4'
subprocess.run([args.ffmpeg,'-y','-v','error','-f','concat','-safe','0','-i',str(concat),'-vsync','vfr','-c:v','libx264','-level:v','4.2','-preset','fast','-crf','18','-pix_fmt','yuv420p','-video_track_timescale','1000000','-movflags','+faststart',str(out)],check=True)
metadata.update(native_timing_video=out.name,native_timing_frame_count=len(frames),
                timing='Variable frame rate: sensor timestamp intervals at 10ms demuxer precision; no output sampling/hold interpolation')
metadata['cfr_reference_fps']=metadata.pop('output_fps')
metadata['cfr_reference_held_output_frames']=metadata.pop('held_output_frames',0)
metadata['native_output_rate']='variable'
(args.directory/'native_timing_metadata.json').write_text(json.dumps(metadata,indent=2))
print(f'Native-timing video: {out}',flush=True)
