"""Persist one immutable result per completed dashboard flight."""
import io
import json
import math
import re
from datetime import datetime
from pathlib import Path
from uuid import uuid4

from PIL import Image, ImageDraw


class FlightResults:
    def __init__(self, root):
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)

    def save(self, state, city, landing_image):
        run_id = datetime.now().strftime('%Y%m%d-%H%M%S') + '-' + uuid4().hex[:8]
        pending = self.root / ('.' + run_id)
        pending.mkdir()
        track = state['trajectory']
        goal = state['selected_destination']
        final = state['odom']
        result = {
            'id': run_id, 'status': state['mission'], 'destination': goal,
            'final': final, 'selected_landing': state['target'],
            'landing_evidence': state['landing_evidence'],
            'horizontal_error_m': math.dist(final[:2], [goal['x'], goal['y']]) if final and goal else None,
            'distance_m': sum(math.dist(a, b) for a, b in zip(track, track[1:])),
            'initial_route': state['route'], 'trajectory': track,
            'obstacles': state['obstacles'], 'events': state['events'],
        }
        (pending/'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
        self.draw_result(result, city, landing_image).save(pending/'summary.png')
        pending.rename(self.root/run_id)

    def list(self):
        keys = ('id', 'status', 'final', 'distance_m', 'horizontal_error_m', 'landing_evidence')
        results = []
        for path in sorted(self.root.glob('*/result.json'), reverse=True)[:20]:
            result = json.loads(path.read_text())
            results.append({key:result.get(key) for key in keys})
        return results

    def file(self, run_id, name):
        if re.fullmatch(r'\d{8}-\d{6}-[0-9a-f]{8}', run_id) and name in ('result.json','summary.png'):
            path = self.root/run_id/name
            if path.is_file():
                return path
        return None

    @staticmethod
    def draw_result(result, city, landing_image):
        route = result['initial_route'].get('waypoints_xy', [])
        track = result['trajectory']
        points = [*route, *track] or [(0, 0)]
        x0,y0 = (min(p[i] for p in points)-12 for i in range(2))
        x1,y1 = (max(p[i] for p in points)+12 for i in range(2))
        scale = min(690/(x1-x0), 540/(y1-y0))
        def xy(p):
            return 25+(p[0]-x0)*scale, 575-(p[1]-y0)*scale
        map_image=Image.new('RGB',(740,605),'#f5f7fb')
        draw=ImageDraw.Draw(map_image)
        for feature in city.get('features', []):
            poly=feature['polygon']
            if len(poly)>2 and feature.get('name')!='regional_terrain':
                draw.polygon([xy(p) for p in poly],outline='#cd6262' if feature.get('cruise_blocking') else '#c2cad4')
        for obs in result['obstacles']:
            p=xy([obs['x'],obs['y']]); w=obs['width']*scale/2; h=obs['depth']*scale/2
            draw.rectangle((p[0]-w,p[1]-h,p[0]+w,p[1]+h),fill='#d64545')
        if len(route)>1: draw.line([xy(p) for p in route], fill='#64748b',width=3)
        if len(track)>1: draw.line([xy(p) for p in track], fill='#1872cf',width=4)
        for p,c in [(result['selected_landing'],'#00a179'),(result['final'],'#164b96')]:
            if p:
                x,y=xy(p); draw.ellipse((x-5,y-5,x+5,y+5),fill=c)
        image=Image.new('RGB',(1200,660),'white')
        image.paste(map_image,(0,42))
        draw=ImageDraw.Draw(image)
        draw.text((22,18),result['status'].split()[0],fill='#25364a')
        draw.text((22,645),'Gray: initial A*   Blue: measured flight   Red: obstacle',fill='#25364a')
        if landing_image:
            with Image.open(io.BytesIO(landing_image)) as frame:
                frame.thumbnail((440,390))
                image.paste(frame,(750,55))
        if result['horizontal_error_m'] is not None:
            draw.text((750,475),f"Horizontal error: {result['horizontal_error_m']:.2f} m",fill='#25364a')
        draw.text((750,505),f"Travel: {result['distance_m']:.1f} m",fill='#25364a')
        return image
