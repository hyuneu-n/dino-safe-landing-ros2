import sys
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'dashboard'))
from ground_policy import GroundPolicy

def tri(z):
 return np.array([[[-100,-100,z],[100,-100,z],[100,100,z]],[[-100,-100,z],[100,100,z],[-100,100,z]]],float)

def policy():
 return GroundPolicy(tri(0),[{'polygon':[[-5,-5],[5,-5],[5,5],[-5,5]],'z_min':0,'z_max':30,'name':'building'}],[-80,-80,80,80])

def test_ground_accepts_clear_surface_rejects_roof_and_edges():
 p=policy(); assert p.validate(20,20)['z']==0
 for xy in [(0,0),(5.5,0),(81,0),(float('nan'),0),(True,20)]:
  with pytest.raises(ValueError): p.validate(*xy)

def test_raised_terrain_is_ground_not_roof_and_missing_is_rejected():
 p=GroundPolicy(tri(12),[],[-80,-80,80,80]);assert p.validate(20,20)['z']==12
 with pytest.raises(ValueError): GroundPolicy(np.empty((0,3,3)),[],[-80,-80,80,80]).validate(20,20)

def test_steep_or_high_terrain_rejected():
 t=tri(0);t[:,:,2]=t[:,:,0]*.3
 with pytest.raises(ValueError): GroundPolicy(t,[],[-80,-80,80,80]).validate(20,20)
 with pytest.raises(ValueError): GroundPolicy(tri(30),[],[-80,-80,80,80]).validate(20,20)

def test_ground_footprint_and_exclusion_geometry():
 p=policy()
 with pytest.raises(ValueError):p.validate(7,0,radius=3)
 assert p.validate(20,20,radius=3)['z']==0

def test_preview_confirmation_is_bound_to_point_and_obstacles():
 from ground_service import GroundService
 from telemetry import SharedState
 import time
 s=SharedState({},city={'world_sha256':'fixed'});s.route={'ground_only':True,'world_sha256':'fixed'}
 s.mission='IDLE';s.odom=[-20.,-20.,7.];s.odom_time=time.monotonic();s.touch('odom');s.touch('mission')
 service=GroundService('unused',s.city,s,policy=policy(),planner=lambda w,a,b:(None,np.array([a,b]),{'status':'OK'}))
 with pytest.raises(ValueError):service.confirm({'x':20,'y':20,'token':[]})
 d=service.preview({'x':20,'y':20});assert d['path']==[[-20.,-20.],[20.,20.]]
 with pytest.raises(ValueError):service.confirm({'x':21,'y':20,'token':d['token']})
 assert service.confirm({'x':20,'y':20,'token':d['token']})['z']==0
 with pytest.raises(ValueError):service.confirm({'x':20,'y':20,'token':d['token']})
 d=service.preview({'x':20,'y':20});s.obstacles.append({'name':'owned','status':'active','x':60,'y':60})
 with pytest.raises(ValueError):service.confirm({'x':20,'y':20,'token':d['token']})
 s.odom_time=0
 with pytest.raises(ValueError):service.preview({'x':20,'y':20})

def test_sized_obstacle_validation_and_owned_delete():
 from obstacles import dimensions,ObstacleManager
 from types import SimpleNamespace
 import threading,time,xml.etree.ElementTree as E
 assert dimensions({})==(3.,3.,32.)
 for body in [{'width':True},{'height':float('inf')},{'depth':0},{'width':20}]:
  with pytest.raises(ValueError):dimensions(body)
 shared=SimpleNamespace(lock=threading.RLock(),odom=[-30,-30,22],odom_time=time.monotonic(),obstacles=[],ground_service=SimpleNamespace(policy=policy()))
 deleted=[];spawned=[];m=ObstacleManager(shared,lambda n,s:spawned.append(s),lambda n:deleted.append(n))
 o=m.place({'x':20,'y':20,'width':4,'depth':2,'height':12})
 assert o['depth']==2 and E.fromstring(spawned[0]).find('.//box/size').text=='4.0 2.0 12.0'
 with pytest.raises(ValueError):m.delete_one('another_server_model')
 assert m.delete_one(o['name'])['ok'] and deleted==[o['name']] and not shared.obstacles


def test_legacy_tick_and_target_behavior_only_gain_explicit_ground_guards():
 import ast,zipfile
 root=Path(__file__).resolve().parents[1]
 with zipfile.ZipFile(root/'artifacts/dashboard_light_20261103/baseline.zip') as z:old=ast.parse(z.read('mission_controller.py').decode())
 new=ast.parse((root/'mission_controller.py').read_text())
 def method(tree,name):return next(n for c in tree.body if isinstance(c,ast.ClassDef) and c.name=='MissionController' for n in c.body if isinstance(n,ast.FunctionDef) and n.name==name)
 class Restore(ast.NodeTransformer):
  def visit_If(self,node):
   if ast.unparse(node.test)=='not self.bypass_points and dist_to_wp < WAYPOINT_ARRIVE_DIST':
    node.test=ast.parse('dist_to_wp < WAYPOINT_ARRIVE_DIST',mode='eval').body
   return self.generic_visit(node)
  def visit_Call(self,node):
   if ast.unparse(node)=='self.compute_local_plan(self.local_goal())':
    return ast.parse('self.compute_local_plan((wx, wy))',mode='eval').body
   if isinstance(node.func,ast.Name) and node.func.id=='getattr' and len(node.args)>1 and isinstance(node.args[1],ast.Constant) and node.args[1].value=='scan_alt':return ast.Name(id='SCAN_ALT',ctx=ast.Load())
   return self.generic_visit(node)
 assert ast.dump(method(old,'tick'),include_attributes=False)==ast.dump(Restore().visit(method(new,'tick')),include_attributes=False)
 target=method(new,'on_target');target.body=[n for n in target.body if not (isinstance(n,ast.If) and isinstance(n.test,ast.Call) and isinstance(n.test.func,ast.Name) and n.test.func.id=='getattr')]
 assert ast.dump(method(old,'on_target'),include_attributes=False)==ast.dump(target,include_attributes=False)
