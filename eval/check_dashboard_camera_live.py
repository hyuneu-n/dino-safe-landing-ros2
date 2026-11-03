"""Actual stationary Gazebo/DINO stream check; not an additional flight trial."""
import argparse
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.request
from PIL import Image
from playwright.sync_api import sync_playwright


def main():
    ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);ap.add_argument('--detector-pid',type=int,required=True);args=ap.parse_args();out=args.output
    assert args.detector_pid>1
    base='http://127.0.0.1:18092'
    def get(path):
        with urllib.request.urlopen(base+path,timeout=3) as r:return r.read()
    def state():return json.loads(get('/api/state'))
    def wait_for(predicate,seconds=90):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            try:
                value=state()
                if predicate(value):return value
            except (OSError,ValueError):pass
            time.sleep(.2)
        raise TimeoutError('stationary live camera condition')
    report=dict(scope='Actual unchanged Gazebo world at initial position + real DINOv2 overlay. Stationary sensor/UI check, no mission or landing success claim.',checks=[],page_errors=[])
    restarted=None
    try:
        a=wait_for(lambda s:s['health']['landing']['state']=='ok' and (s['health']['landing'].get('source_stamp') or 0)>0)
        initial=a['health']['landing']['source_stamp']
        b=wait_for(lambda s:(s['health']['landing'].get('source_stamp') or 0)>initial)
        report['checks'].append('real overlay RGB source stamp advances')
        report['source_stamps']=[initial,b['health']['landing']['source_stamp']]
        raw=get('/api/landing.jpg');(out/'actual_stationary_overlay.jpg').write_bytes(raw);Image.open(io.BytesIO(raw)).save(out/'actual_stationary_overlay.png')
        with sync_playwright() as p:
            browser=p.chromium.launch(headless=True,args=['--no-sandbox']);page=browser.new_page(viewport={'width':1440,'height':1000})
            page.on('pageerror',lambda e:report['page_errors'].append(str(e)))
            page.goto(base,wait_until='domcontentloaded');page.locator('[data-camera="landing"]').click()
            page.wait_for_function("document.querySelector('#camera-state').textContent==='실시간'")
            report['checks'].append('actual landing tab receives real DINO image')
            os.kill(args.detector_pid,signal.SIGTERM)
            wait_for(lambda s:s['health']['landing']['state']=='stale',10)
            page.wait_for_timeout(300)
            assert page.locator('#camera').evaluate("e=>e.classList.contains('hidden')")
            report['checks'].append('owned detector stopped: stale endpoint and LIVE hidden')
            log=(out/'detector_recovery.log').open('w')
            restarted=subprocess.Popen(['/home/hyuneun/venv_ros/bin/python','landing_detector.py'],stdout=log,stderr=subprocess.STDOUT)
            c=wait_for(lambda s:s['health']['landing']['state']=='ok' and (s['health']['landing'].get('source_stamp') or 0)>report['source_stamps'][-1])
            page.wait_for_function("document.querySelector('#camera-state').textContent==='실시간'")
            report['checks'].append('actual detector restart recovers camera without page reload')
            report['recovered_source_stamp']=c['health']['landing']['source_stamp']
            assert not report['page_errors']
            browser.close();report['passed']=True
    finally:
        if restarted:
            restarted.terminate()
            try:restarted.wait(timeout=10)
            except subprocess.TimeoutExpired:restarted.kill();restarted.wait()
        (out/'camera_live_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,ensure_ascii=False))

if __name__=='__main__':main()
