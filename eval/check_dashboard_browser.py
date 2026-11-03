"""Synthetic browser regression only. Never used as flight/image evidence."""
import argparse
import io
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
from http.server import ThreadingHTTPServer
from PIL import Image
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'dashboard'))
from dashboard_server import make_handler
from telemetry import SharedState


def main():
    ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);args=ap.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    city=json.loads((ROOT/'artifacts/dashboard_finalization_20261102/city_map.json').read_text())
    manifest=json.loads((ROOT/'worlds/generated/metropolis_seed0.waypoints.json').read_text())
    s=SharedState(manifest,city,{'campus_delivery':3,'mcdonalds_delivery':3,'subway_delivery':3,'civic_plaza':3})
    s.odom=[330,320,22];s.motion={'speed_mps':4.,'yaw_rad':.3};s.mission='CRUISE H2 wp10/20'
    s.route=dict(world_sha256=city['world_sha256'],surface_z_m=12,waypoints_xy=[[-210,-88],[300,300],[340,330]],target_xy=[340,330])
    s.planning={'status':'OK','candidate_count':100,'valid_count':65,'visualized_candidate_count':64,'plan_ms':80.,'prediction_segment_sec':.5}
    s.selected_path=[[330+i*.1,320+i*.02] for i in range(31)]
    s.candidates=[dict(blocked=False,segments=[[[330,320],[333,322]]])]
    s.trajectory=[[329,319,22],[330,320,22]]
    buf=io.BytesIO();Image.new('RGB',(640,400),'#35465e').save(buf,format='JPEG')
    s.images={'chase':buf.getvalue(),'landing':buf.getvalue()}
    active={'value':True}
    def heartbeat():
        while active['value']:
            with s.lock:
                s.odom_time=time.monotonic()
                for key in ('odom','mission','planning','candidates','selected_path','setpoint','chase','landing','front_depth','down_depth'):
                    s.touch(key)
            time.sleep(.1)
    beat=threading.Thread(target=heartbeat,daemon=True);beat.start()
    server=ThreadingHTTPServer(('127.0.0.1',0),make_handler(s,SimpleNamespace()))
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    report={'scope':'SYNTHETIC UI TEST ONLY; not a ROS/flight result','checks':[],'console_errors':[],'page_errors':[]}
    try:
        with sync_playwright() as p:
            browser=p.chromium.launch(headless=True,args=['--no-sandbox'])
            page=browser.new_page(viewport={'width':1920,'height':1080})
            page.on('pageerror',lambda e:report['page_errors'].append(str(e)))
            page.on('console',lambda m:report['console_errors'].append(m.text) if m.type=='error' else None)
            page.goto(f'http://127.0.0.1:{server.server_port}',wait_until='domcontentloaded')
            page.wait_for_function("document.querySelector('#camera-state').textContent==='실시간'")
            page.evaluate('document.fonts.ready')
            assert page.locator('[data-destination="campus_delivery"]').is_enabled()
            assert not page.locator('[data-destination="mcdonalds_delivery"]').is_enabled()
            report['checks'].append('campus supported at surface12; ground destinations locked')
            assert page.evaluate('city.features.length')>100
            assert page.evaluate("state.planning.candidate_count") == 100
            report['checks'].append('actual SDF map loaded; explicit candidate counts rendered')
            assert page.evaluate("""document.fonts.check('14px "Noto Sans KR"', '서경대학교')""")
            page.screenshot(path=str(args.output/'SYNTHETIC_FIXTURE_layout.png'))
            report['checks'].append('bundled Korean font loaded; fixture screenshot is not flight evidence')
            page.locator('#overview-mode').click()
            assert page.locator('#overview-label').inner_text().startswith('전체 도시')
            page.locator('#overview-mode').click()
            report['checks'].append('full city and flight-area overview toggles')
            for width in (1920,1440,900,390):
                page.set_viewport_size({'width':width,'height':1080});page.wait_for_timeout(200)
                assert page.evaluate('document.documentElement.scrollWidth<=innerWidth'),f'horizontal overflow {width}'
                report['checks'].append(f'no horizontal overflow at {width}px')
            page.set_viewport_size({'width':1920,'height':1080})
            page.locator('[data-camera="landing"]').click();page.wait_for_timeout(300)
            assert page.locator('#camera-state').inner_text()=='실시간'
            active['value']=False;beat.join();page.wait_for_timeout(2500)
            assert page.locator('#camera').evaluate("e=>e.classList.contains('hidden')")
            assert page.locator('#phase').inner_text()=='자료 수신 대기'
            assert page.locator('#camera-state').inner_text()!='실시간'
            report['checks'].append('old odom and camera hidden; no false LIVE or LANDED')
            active['value']=True;beat=threading.Thread(target=heartbeat,daemon=True);beat.start();page.wait_for_timeout(500)
            page.wait_for_function("document.querySelector('#camera-state').textContent==='실시간'")
            report['checks'].append('camera/state recover after new receipts')
            page.route('**/api/state',lambda route:route.abort());page.wait_for_timeout(500)
            assert page.locator('#connection').inner_text()=='대시보드 서버 연결 끊김'
            assert page.locator('#camera').evaluate("e=>e.classList.contains('hidden')")
            report['checks'].append('server failure hides current values and camera')
            browser.close()
        assert not report['page_errors'],report['page_errors']
        # Network errors intentionally caused above are recorded, not classified as JS crashes.
        report['passed']=True
    finally:
        active['value']=False;server.shutdown();thread.join();server.server_close()
        (args.output/'browser_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,ensure_ascii=False))

if __name__=='__main__':main()
