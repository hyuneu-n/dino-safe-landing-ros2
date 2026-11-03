"""Browser/API fixture checks, explicitly not flight evidence."""
import json,sys,threading,time,urllib.request
from pathlib import Path
from types import SimpleNamespace
R=Path(__file__).resolve().parents[1];sys.path[:0]=[str(R),str(R/'dashboard'),str(Path.home()/'.cache/safe_landing_browser_deps')]
from http.server import ThreadingHTTPServer
from telemetry import SharedState
from dashboard_server import make_handler
from city_map import build_city_map
from ground_service import GroundService
from obstacles import ObstacleManager
from playwright.sync_api import sync_playwright

def main():
 out=R/'artifacts/dashboard_light_20261103';out.mkdir(exist_ok=True)
 city=build_city_map(R/'worlds/generated/metropolis_seed0.world',json.loads((R/'worlds/generated/metropolis_seed0.waypoints.json').read_text()))
 shared=SharedState({},city=city);shared.route={'ground_only':True,'world_sha256':city['world_sha256'],'waypoints_xy':[[-210,-88],[172,68]],'surface_z_m':0};shared.mission='IDLE'
 shared.ground_service=GroundService(str(R/'worlds/generated/metropolis_seed0.world'),city,shared)
 node=SimpleNamespace();node.obstacle_manager=ObstacleManager(shared,lambda *a:None,lambda *a:None)
 def select(d):
  with shared.lock:shared.selected_destination=d;shared.goal_request={'state':'accepted','target_xy':[d['x'],d['y']],'created':time.monotonic(),'reason':'TEST FIXTURE accepted; no flight'}
 node.select_destination=select
 server=ThreadingHTTPServer(('127.0.0.1',18085),make_handler(shared,node));thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
 stop=threading.Event()
 def tick():
  stamp=1.
  while not stop.wait(.1):
   with shared.lock:shared.record_odom([-210.,-88.,7.],stamp,0);shared.touch('mission');stamp+=.1
 ticker=threading.Thread(target=tick,daemon=True);ticker.start();errors=[];checks=[];requests=[]
 try:
  with sync_playwright() as p:
   browser=p.chromium.launch(headless=True,args=['--no-sandbox']);page=browser.new_page(viewport={'width':1600,'height':1050})
   page.on('pageerror',lambda e:errors.append(str(e)));page.on('request',lambda r:requests.append(r.url) if r.url.endswith('/api/preview') else None)
   page.goto('http://127.0.0.1:18085');page.wait_for_function("state.connected&&city.features&&city.features.length>100");page.evaluate('document.fonts.ready')
   assert page.locator('body').evaluate("e=>getComputedStyle(e).backgroundColor")in ('rgb(244, 246, 248)','rgb(233, 237, 240)');checks.append('light theme')
   bounds=page.locator('#map').bounding_box();x=bounds['x']+bounds['width']*.4;y=bounds['y']+bounds['height']*.4
   before=page.evaluate("({...document.querySelector('#map').mapView})");count=len(requests)
   page.mouse.move(x,y);page.mouse.down();page.mouse.move(x+70,y+35,steps=8);page.mouse.up();page.wait_for_timeout(200)
   after=page.evaluate("({...document.querySelector('#map').mapView})");assert after['cx']!=before['cx'] and len(requests)==count;checks.append('drag pans without selecting goal')
   page.mouse.move(x,y);page.mouse.wheel(0,-200);page.wait_for_timeout(200);assert page.evaluate("document.querySelector('#map').mapView.scale")>after['scale'];checks.append('wheel zoom')
   page.locator('#reset-map').click()
   def click_world(a,b):
    q=page.evaluate('p=>CityMap.project(p,document.querySelector("#map").mapView)',[a,b]);box=page.locator('#map').bounding_box();page.mouse.click(box['x']+q[0],box['y']+q[1])
   click_world(-179,-88);click_world(-180,-88);page.wait_for_function("draft&&draft.valid&&draft.type==='goal'",timeout=20000)
   assert abs(page.evaluate('draft.x')+180)<.01;assert '다른 경로' not in page.locator('#selection-status').inner_text();checks.append('latest rapid click wins without busy rejection');assert page.locator('#confirm-selection').inner_text()=='여기로 비행';checks.append('click ground previews actual A* before flight')
   page.locator('#confirm-selection').click();page.wait_for_function("state.goal_request?.state==='accepted'");page.wait_for_function("document.querySelector('#selection-status').textContent.includes('경로가 수락')");checks.append('explicit confirmation posts goal and displays acceptance')
   with shared.lock:shared.goal_request=None
   blocked=None
   for f in city['features']:
    if f['z_max']<25 or not f['name'].startswith('downtown'):continue
    px=sum(p[0] for p in f['polygon'])/len(f['polygon']);py=sum(p[1] for p in f['polygon'])/len(f['polygon'])
    if -230<px<200 and -100<py<100:
     try:shared.ground_service.policy.validate(px,py)
     except ValueError:blocked=(px,py);break
   assert blocked;page.locator('#goal-mode').click();click_world(*blocked);page.wait_for_function("draft&&!draft.pending&&!draft.valid");assert page.locator('#confirm-selection').is_disabled();checks.append('building point rejected with reason')
   page.locator('[data-expand=local-panel]').click();assert page.locator('.local-panel').evaluate("e=>e.getBoundingClientRect().width")>1200;page.keyboard.press('Escape');checks.append('local map expansion and restore')
   page.locator('[data-analysis=pca]').click();assert page.locator('#analysis-note').inner_text().find('안전 판정이 아닙니다')>=0;checks.append('PCA explanation and manual selection')
   page.locator('#obstacle-mode').click();page.locator('[data-preset=pillar]').click();assert page.locator('#obstacle-height').input_value()=='12';checks.append('pillar preset')
   page.locator('#obstacle-mode').click();page.locator('#obstacle-width').fill('4');page.locator('#obstacle-depth').fill('2');page.locator('#obstacle-height').fill('12');click_world(-180,-88)
   page.wait_for_function("draft&&draft.valid&&draft.type==='obstacle'");assert len(shared.obstacles)==0;checks.append('sized obstacle preview does not spawn')
   page.locator('#confirm-selection').click();page.wait_for_function("state.obstacles.length===1");assert shared.obstacles[0]['width']==4 and shared.obstacles[0]['depth']==2;checks.append('explicit sized obstacle placement')
   page.locator('#remove-mode').click();click_world(-180,-88);page.wait_for_function("draft?.type==='remove'");page.locator('#confirm-selection').click();page.wait_for_function("state.obstacles.length===0");checks.append('single owned obstacle delete')
   for width in [1920,900,390]:
    page.set_viewport_size({'width':width,'height':1000});page.wait_for_timeout(150);assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
   checks.append('no horizontal overflow at desktop/tablet/mobile')
   page.set_viewport_size({'width':1600,'height':1050});page.screenshot(path=str(out/'browser_fixture.png'))
   browser.close()
  assert not errors,errors
  (out/'browser_checks.json').write_text(json.dumps({'scope':'HTTP/ROS-free interaction fixture; spawn/flight callbacks are test doubles, not flight evidence','passed':True,'checks':checks,'page_errors':errors},ensure_ascii=False,indent=2))
  print(json.dumps({'passed':True,'checks':checks,'page_errors':errors},ensure_ascii=False))
 finally:stop.set();server.shutdown();server.server_close();ticker.join(timeout=2)
if __name__=='__main__':main()
