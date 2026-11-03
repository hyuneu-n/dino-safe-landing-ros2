"""Real ROS/Gazebo ground-click, placement and two-height landing check."""
from pathlib import Path
import json,time,sys,math,threading,urllib.request,urllib.error,shutil,hashlib
R=Path(__file__).resolve().parents[1];sys.path[:0]=[str(R),str(Path.home()/'.cache/safe_landing_browser_deps')]
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from playwright.sync_api import sync_playwright
from eval.audit_full_flight import audit as audit_boxes
from eval.audit_mesh_flight import audit as audit_meshes

def main():
 out=Path(sys.argv[1]);base='http://127.0.0.1:18084';report={'scope':'Real unchanged-city Gazebo/ROS, user map clicks and confirmed goals; no generated trajectory','trials':[],'checks':[],'page_errors':[],'passed':False};positions=[];stop=threading.Event();last_stage='startup'
 def stage(name):
  nonlocal last_stage;last_stage=name
  (out.parent/'progress.json').write_text(json.dumps({'stage':name,'wall':time.time(),'trials':report['trials']},ensure_ascii=False,indent=2))
 def request(path,body=None):
  req=urllib.request.Request(base+path,data=json.dumps(body).encode() if body is not None else None,headers={'Content-Type':'application/json'})
  with urllib.request.urlopen(req,timeout=20) as response:return json.load(response)
 def state():return request('/api/state')
 def wait(predicate,seconds):
  deadline=time.monotonic()+seconds
  while time.monotonic()<deadline:
   try:
    s=state()
    if predicate(s):return s
   except (OSError,ValueError):pass
   time.sleep(.2)
  raise TimeoutError(last_stage)
 rclpy.init();node=Node('ground_dashboard_measurement')
 def odom(m):
  p=m.pose.pose.position;stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;positions.append([stamp,p.x,p.y,p.z])
 node.create_subscription(Odometry,'/drone/odom',odom,qos_profile_sensor_data)
 def spin():
  while not stop.is_set():rclpy.spin_once(node,timeout_sec=.1)
 thread=threading.Thread(target=spin,daemon=True);thread.start()
 try:
  stage('waiting for real ROS dashboard')
  wait(lambda s:s['connected'] and s['route'].get('ground_only') and s['mission'].startswith('WAITING_FOR_DESTINATION'),110)
  with sync_playwright() as p:
   browser=p.chromium.launch(headless=True,args=['--no-sandbox']);page=browser.new_page(viewport={'width':1700,'height':1100},device_scale_factor=1)
   page.on('pageerror',lambda e:report['page_errors'].append(str(e)))
   page.goto(base);page.wait_for_function("state.connected&&city.features?.length>100");page.evaluate('document.fonts.ready')
   def click_xy(x,y):
    page.locator('#reset-map').click();q=page.evaluate('p=>CityMap.project(p,document.querySelector("#map").mapView)',[x,y]);b=page.locator('#map').bounding_box();page.mouse.click(b['x']+q[0],b['y']+q[1])
   stage('real sized obstacle placement and deletion')
   page.locator('#obstacle-mode').click();page.locator('#obstacle-width').fill('4');page.locator('#obstacle-depth').fill('2');page.locator('#obstacle-height').fill('12');click_xy(-180,-88)
   page.wait_for_function("draft?.valid&&draft.type==='obstacle'",timeout=20000);page.locator('#confirm-selection').click()
   s=wait(lambda s:len(s['obstacles'])==1 and s['obstacles'][0]['status']=='active',12);assert s['obstacles'][0]['status']=='active';report['checks'].append('real Gazebo 4x2x12m obstacle spawn confirmed')
   page.screenshot(path=str(out/'obstacle_placed.png'))
   page.locator('#remove-mode').click();click_xy(-180,-88);page.wait_for_function("draft?.type==='remove'");page.locator('#confirm-selection').click();wait(lambda s:not s['obstacles'],10);report['checks'].append('real single owned obstacle deletion confirmed')
   for label,goal in [('city_ground',[-180.,-88.]),('campus_ground',[310.,340.])]:
    stage(label+' preview and confirmed click');page.locator('#goal-mode').click();click_xy(*goal)
    page.wait_for_function("draft?.valid&&draft.type==='goal'",timeout=25000);preview=page.evaluate('({ground:draft.destination,path:draft.path})')
    assert preview['ground']['ground_only'];start=len(positions);began=time.monotonic()
    page.screenshot(path=str(out/(label+'_preview.png')));page.locator('#confirm-selection').click()
    wait(lambda s:s['goal_request'] and s['goal_request']['state']=='accepted' and math.dist(s['route'].get('target_xy',[999,999]),goal)<.01,25)
    deadline=time.monotonic()+320;seen_flight=False;saved=False
    while time.monotonic()<deadline:
     s=state();phase=s['mission'].split(' ')[0]
     if phase=='ABORTED':raise RuntimeError(label+' actual ABORTED: '+s['mission'])
     if phase in ('TAKEOFF','CRUISE','ARRIVE','SCAN','DESCEND'):seen_flight=True
     if phase=='CRUISE' and not saved:
      page.wait_for_timeout(200);page.screenshot(path=str(out/(label+'_flight.png')));saved=True
     if phase=='LANDED' and seen_flight:
      error=math.dist(s['odom'][:2],goal);ground=s['route']['surface_z_m']
      assert error<=2,('arrival',error)
      assert abs((s['odom'][2]-.35)-ground)<.15,('ground-only landing',s['odom'],ground)
      page.wait_for_timeout(250);page.screenshot(path=str(out/(label+'_landed.png')))
      report['trials'].append({'name':label,'goal':goal,'surface_z_m':ground,'final_position':s['odom'],'goal_error_m':error,'elapsed_wall_s':time.monotonic()-began,'sample_start':start,'sample_end':len(positions),'passed':True});break
     stage(label+' '+s['mission']);time.sleep(.25)
    else:raise TimeoutError(label+' did not land')
   browser.close()
  assert not report['page_errors']
  stage('independent geometry audits')
  shutil.copy2(R/'worlds/generated/metropolis_seed0.world',out/'audit_world.world')
  (out/'flight_samples.json').write_text(json.dumps({'positions':positions}))
  boxes=audit_boxes(positions,out/'audit_world.world');(out/'full_flight_audit.json').write_text(json.dumps(boxes,indent=2));assert boxes['collision_free'],boxes
  meshes=audit_meshes(positions,out/'audit_world.world');(out/'mesh_flight_audit.json').write_text(json.dumps(meshes,indent=2));assert meshes['mesh_surface_clear'],meshes
  report['passed']=True;stage('complete')
 finally:
  stop.set();thread.join(timeout=3);node.destroy_node();rclpy.shutdown()
  report['last_stage']=last_stage;(out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
 print(json.dumps(report,ensure_ascii=False))
if __name__=='__main__':main()
