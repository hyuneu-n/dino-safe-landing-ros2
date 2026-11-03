"""Capture a real running ROS dashboard. No simulated telemetry or drawn flight frames."""
import argparse
import io
import json
import math
from pathlib import Path
import time
import urllib.request
from PIL import Image
from playwright.sync_api import sync_playwright


def get(base,path):
    with urllib.request.urlopen(base+path,timeout=5) as r:return r.read()


def main():
    ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);ap.add_argument('--base',default='http://127.0.0.1:18082');ap.add_argument('--record',action='store_true');ap.add_argument('--select-campus',action='store_true');ap.add_argument('--timeout',type=float,default=400);args=ap.parse_args()
    out=args.output;out.mkdir(parents=True,exist_ok=True);sources=out/'source_frames';sources.mkdir(exist_ok=True)
    report={'scope':'Live HTTP responses from actual ROS dashboard/Gazebo; no trajectory interpolation',
            'viewport':[1920,1080],'recording':args.record,'frames':{},'page_errors':[],'console_errors':[],
            'started_wall':time.time(),'live_checks':{},'samples':0}
    deadline=time.monotonic()+args.timeout
    while True:
        try:get(args.base,'/api/state');break
        except Exception:
            if time.monotonic()>deadline:raise TimeoutError('live dashboard HTTP unavailable')
            time.sleep(.25)
    with sync_playwright() as p:
        browser=p.chromium.launch(headless=True,args=['--no-sandbox'])
        options={'viewport':{'width':1920,'height':1080},'device_scale_factor':1}
        if args.record:options.update(record_video_dir=str(out/'native_video'),record_video_size={'width':1920,'height':1080})
        context=browser.new_context(**options);page=context.new_page();video=page.video
        page.on('pageerror',lambda e:report['page_errors'].append(str(e)))
        page.on('console',lambda m:report['console_errors'].append(m.text) if m.type=='error' else None)
        page.goto(args.base,wait_until='domcontentloaded')
        page.evaluate('document.fonts.ready')
        clicked=False;landed_time=None
        try:
            with (out/'browser_samples.jsonl').open('w',buffering=1) as samples:
                while time.monotonic()<deadline:
                    raw=get(args.base,'/api/state');state=json.loads(raw);report['samples']+=1
                    samples.write(json.dumps(dict(wall=time.time(),mission=state['mission'],odom=state['odom'],health=state['health'],
                        planning=state['planning'],route=state['route'],goal_request=state['goal_request']))+'\n')
                    phase=state['mission'].split(' ')[0]
                    if args.select_campus and not clicked and phase=='WAITING_FOR_DESTINATION':
                        button=page.locator('[data-destination="campus_delivery"]')
                        if button.count() and button.is_enabled():
                            page.screenshot(path=str(sources/'destination_ready.png'))
                            button.click();clicked=True;report['destination_clicked_wall']=time.time()
                    live=state['connected'] and state['health']['chase']['state']=='ok'
                    planning=state['planning'];pos=state['odom'] or [0,0,0];distance=math.hypot(pos[0]-340,pos[1]-330)
                    label=None
                    if phase=='CRUISE' and planning.get('status')=='OK' and state['candidates'] and state['selected_path'] and live:
                        report['live_checks'].update(global_route=bool(state['route'].get('waypoints_xy')),candidate_segments=sum(len(g['segments']) for g in state['candidates']),
                            selected_path_points=len(state['selected_path']),actual_trail_points=len(state['trajectory']),next_command=state['setpoint'],
                            camera_fresh=True,candidate_count=planning.get('candidate_count'),map_features=page.evaluate('city.features.length'))
                        if 'flight_paths' not in report['frames'] and 100<distance<550 and len(state['trajectory'])>80 and state['motion'].get('speed_mps',0)>2:label='flight_paths'
                        elif 'campus_approach' not in report['frames'] and distance<65:label='campus_approach'
                    if phase in ('ARRIVE','SCAN') and 'campus_approach' not in report['frames'] and live:label='campus_approach'
                    if phase=='LANDED' and 'campus_landed' not in report['frames'] and live:label='campus_landed'
                    if label:
                        page.wait_for_timeout(120)
                        path=sources/(label+'.png');page.screenshot(path=str(path))
                        record=dict(path=str(path.resolve()),wall=time.time(),state_sample_wall=state['sample_wall'],mission=state['mission'],position=pos,
                                    distance_to_nominal_target_m=distance,health=state['health'],viewport=[1920,1080],motion=state['motion'],source='Native browser screenshot; live Gazebo camera + ROS telemetry',
                                    route_world_sha256=state['route'].get('world_sha256'))
                        for key in ('chase','landing'):
                            if state['health'][key]['state']!='ok':continue
                            try:
                                data=get(args.base,f'/api/{key}.jpg');jpg=sources/f'{label}_{key}.jpg';jpg.write_bytes(data)
                                im=Image.open(io.BytesIO(data));png=jpg.with_suffix('.png');im.save(png)
                                record[key]=dict(jpeg=str(jpg.resolve()),png=str(png.resolve()),size=list(im.size),source='Native resolution ROS camera/overlay encoded by backend JPEG quality82, decoded without resize')
                            except Exception as e:record[key]={'error':str(e)}
                        (sources/(label+'.json')).write_text(json.dumps(record,ensure_ascii=False,indent=2));report['frames'][label]=record
                    if phase=='LANDED':
                        if landed_time is None:landed_time=time.monotonic()
                        if time.monotonic()-landed_time>2:break
                    if phase=='ABORTED':raise RuntimeError('Actual mission aborted; evidence preserved')
                    page.wait_for_timeout(200)
            if landed_time is None:raise TimeoutError('Actual campus did not land before capture timeout')
            report['live_checks']['no_horizontal_overflow']=page.evaluate('document.documentElement.scrollWidth<=innerWidth')
            report['live_checks']['campus_surface_z_m']=state['route'].get('surface_z_m')
            report['live_checks']['destination_request']=state['goal_request']
            report['passed']=not report['page_errors'] and all(k in report['frames'] for k in ('flight_paths','campus_approach','campus_landed'))
        finally:
            context.close()
            if video:report['native_video']=str(Path(video.path()).resolve())
            browser.close();report['finished_wall']=time.time()
            (out/'live_browser_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='frames'},ensure_ascii=False))
    return 0 if report.get('passed') else 1

if __name__=='__main__':raise SystemExit(main())
