"""State/API/geometry regression tests; synthetic fixtures are not flight evidence."""
import io
import json
import math
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import urllib.request
import urllib.error
from http.server import ThreadingHTTPServer
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'dashboard'))
from telemetry import SharedState, prior_validation
from city_map import build_city_map, pose_matrix
from dashboard_server import make_handler


def configured(surface=12):
    spots = [dict(id='campus', label='학교', x=340, y=330, z=12, requires_elevation_support=True),
             dict(id='ground', label='지상', x=20, y=0, z=0)]
    s = SharedState({'landing_spots': spots}, {'world_sha256': 'map'}, {'campus': 3, 'ground': 3})
    s.odom, s.odom_time = [0, 0, 22], time.monotonic()
    s.touch('odom', 1.)
    s.touch('mission')
    s.mission = 'IDLE'
    s.set_route(dict(surface_z_m=surface, world_sha256='map', target_xy=[340, 330], waypoints_xy=[[0, 0], [340, 330]]))
    return s


def test_age_duplicate_reverse_and_invalid_frames():
    s = SharedState({})
    assert s.health(10)['odom']['state'] == 'missing'
    assert s.touch('odom', 1., now=10)
    assert not s.touch('odom', 1., now=11)
    assert not s.touch('odom', .5, now=11)
    assert s.health(11)['odom']['state'] == 'stale'
    assert s.touch('odom', 2., valid=False, reason='nonfinite', now=12)
    assert s.health(12)['odom']['state'] == 'invalid'
    assert not s.touch('odom', math.nan, now=12)


def test_supported_elevation_and_live_capability():
    s = configured()
    campus, ground = s.destinations
    assert s.destination_status(campus)[0]
    assert not s.destination_status(ground)[0]
    s.route['surface_z_m'] = 0
    assert not s.destination_status(campus)[0]
    assert s.destination_status(ground)[0]
    s.mission = 'DESCEND'
    assert not s.destination_status(ground)[0]
    s.mission = 'IDLE'
    s.odom_time -= 10
    assert not s.destination_status(ground)[0]


def test_no_false_goal_acceptance_and_snapshot_isolation():
    s = configured()
    s.goal_request = dict(state='pending', created=time.monotonic(), target_xy=[20., 0.])
    s.set_route(dict(target_xy=[340., 330.]))
    assert s.goal_request['state'] == 'pending'
    s.set_route(dict(target_xy=[20., 0.]))
    assert s.goal_request['state'] == 'accepted'
    snap = s.snapshot()
    snap['route']['target_xy'][0] = 999
    assert s.route['target_xy'][0] == 20
    s.goal_request.update(state='pending', created=time.monotonic()-21)
    assert s.snapshot()['goal_request']['state'] == 'timeout'


def test_sdf_link_rotation_height_and_no_fake_geometry(tmp_path):
    world = tmp_path/'map.world'
    world.write_text('''<sdf version="1.6"><world name="t"><model name="building"><pose>10 20 5 0 0 1.5707963267948966</pose><link name="l"><pose>2 0 0 0 0 0</pose><collision name="c"><geometry><box><size>2 4 6</size></box></geometry></collision></link></model></world></sdf>''')
    d = build_city_map(world, {})
    assert len(d['features']) == 1
    f = d['features'][0]
    xy = np.asarray(f['polygon'])
    assert np.allclose(xy.min(axis=0), [8, 21])
    assert np.allclose(xy.max(axis=0), [12, 23])
    assert (f['z_min'], f['z_max'], f['cruise_blocking']) == (2., 8., False)
    assert d['unsupported'] == []


def test_prior_evidence_requires_original_hash():
    ledger = ROOT/'artifacts/finalization_20261029/final_v2/results.json'
    world_hash = '9039ac7e019b4e0411a4988a18be3ea32a7223df854c09a72aef637f2e115f09'
    assert prior_validation(ledger, world_hash)['campus_delivery'] == 3
    assert prior_validation(ledger, 'wrong') == {}


def test_api_elevation_ack_camera_stale_and_map():
    s = configured()
    requests = []
    def select(spot):
        requests.append(spot['id'])
        s.goal_request = dict(state='pending', created=time.monotonic(), target_xy=[spot['x'], spot['y']])
    server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(s, SimpleNamespace(select_destination=select)))
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    def request(path, payload=None):
        req = urllib.request.Request(f'http://127.0.0.1:{server.server_port}'+path,
            data=None if payload is None else json.dumps(payload).encode(), headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req) as response:
                return response.status, response.read()
        except urllib.error.HTTPError as e:
            return e.code, e.read()
    try:
        assert request('/api/destination', {'id': 'ground'})[0] == 400
        assert request('/api/destination', {'id': 'campus'})[0] == 202
        assert requests == ['campus']
        assert request('/api/destination', {'id': 'unknown'})[0] == 404
        assert request('/api/map')[0] == 200
        s.images['chase'] = b'test fixture'
        assert request('/api/chase.jpg')[0] == 503
        s.touch('chase', 1.)
        assert request('/api/chase.jpg')[0] == 200
        s.samples['chase']['received'] -= 3
        assert request('/api/chase.jpg')[0] == 503
    finally:
        server.shutdown(); worker.join(); server.server_close()


def test_control_functions_unchanged_from_preserved_baseline():
    import ast
    baseline = ROOT/'artifacts/dashboard_finalization_20261102/baseline/source/mission_controller.py'
    def methods(p):
        tree = ast.parse(p.read_text())
        # Candidate display count is telemetry, not a control change.
        class NormalizeDisplay(ast.NodeTransformer):
            def visit_Dict(self,node):
                for i,key in enumerate(node.keys):
                    if isinstance(key,ast.Constant) and key.value=='visualized_candidate_count':
                        node.values[i]=ast.parse('min(64,len(result.candidates))',mode='eval').body
                return self.generic_visit(node)
        tree=NormalizeDisplay().visit(tree)
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'MissionController')
        return {n.name: ast.dump(n, include_attributes=False) for n in cls.body if isinstance(n, ast.FunctionDef)}
    old, new = methods(baseline), methods(ROOT/'mission_controller.py')
    changed = {name for name in old if old[name] != new[name]}
    assert changed == {'__init__', '_publish_plan_visuals', 'on_click_point', 'destroy_node', 'on_target', 'tick', 'control_tick', 'compute_local_plan'}
    # Local bypass and route telemetry are explicitly allowed changes.
    assert 'publish_ground_goal' in new
    assert 'publish_global_route' in new and 'publish_goal_response' in new


def goal_methods():
    import ast
    import os
    import math
    tree = ast.parse((ROOT/'mission_controller.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'MissionController')
    methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in ('on_click_point', 'consume_global_goal')]
    from mission_goal import anchor_route
    scope = {'time': __import__('time'),'os': os, 'math': math, 'LOCAL_PLANNER_ALGORITHM': 'velocity_rollout', 'PointStamped': object,
             'dist2': lambda a,b: math.hypot(a[0]-b[0],a[1]-b[1]), 'prepare_goal': object(), 'anchor_route': anchor_route}
    exec(compile(ast.fix_missing_locations(ast.Module(body=methods, type_ignores=[])), '<goal-methods>', 'exec'), scope)
    return scope


def test_initial_prepared_goal_starts_without_blocking_replan(monkeypatch):
    scope = goal_methods();monkeypatch.setenv('GLOBAL_PLANNER_WORLD','synthetic-test-world')
    responses=[]
    c=SimpleNamespace(state='IDLE',pos=[0,0,7],goal_future=None,target_xy=(10.,10.),waypoints=[(0,0),(10,10)],
        publish_global_route=lambda:None,publish_goal_response=lambda *a:responses.append(a))
    scope['on_click_point'](c,SimpleNamespace(point=SimpleNamespace(x=10.,y=10.)))
    assert c.state=='TAKEOFF' and c.goal_future is None and responses[-1][1]


def test_async_goal_apply_rejection_and_anchor(monkeypatch):
    from concurrent.futures import Future
    from mission_goal import anchor_route
    scope=goal_methods();monkeypatch.setenv('GLOBAL_PLANNER_WORLD','synthetic-test-world')
    replies=[];future=Future()
    c=SimpleNamespace(state='IDLE',pos=[0,0,7],goal_future=None,target_xy=(1,1),waypoints=[(0,0),(1,1)],
        navigation_watchdog=SimpleNamespace(reset=lambda *a:None),plan_generation=0,goal_executor=SimpleNamespace(submit=lambda *a:future),
        publish_global_route=lambda:None,publish_goal_response=lambda *a:replies.append(a),
        get_logger=lambda:SimpleNamespace(warn=lambda *a:None))
    goal=SimpleNamespace(point=SimpleNamespace(x=10.,y=10.))
    scope['on_click_point'](c,goal)
    assert c.state=='IDLE' and c.target_xy==(1,1) and c.goal_future is future
    scope['consume_global_goal'](c)
    assert c.state=='IDLE'  # unfinished worker never blocks or applies partial results
    grid=SimpleNamespace(segment_free=lambda *a:True)
    future.set_result((grid,np.array([[0.,0.],[10.,10.]]),{'status':'OK'}))
    scope['consume_global_goal'](c)
    assert c.state=='TAKEOFF' and c.target_xy==(10.,10.) and replies[-1][1]
    assert anchor_route(SimpleNamespace(segment_free=lambda *a:False),[[0,0],[10,10]],[1,1]) is None
    failed=Future();failed.set_result((None,None,{'status':'BLOCKED_ENDPOINT'}))
    c.state='IDLE';c.goal_future=failed;c.goal_request_context=((20,20),c.plan_generation)
    scope['consume_global_goal'](c)
    assert c.state=='IDLE' and c.target_xy==(10.,10.) and not replies[-1][1]
    changed=Future();changed.set_result((grid,np.array([[0,0],[5,5]]),{}))
    c.state='DESCEND';c.goal_future=changed;c.goal_request_context=((5,5),c.plan_generation)
    scope['consume_global_goal'](c)
    assert c.state=='DESCEND' and c.target_xy==(10.,10.) and not replies[-1][1]


def test_speed_is_measured_from_odom_not_kinematic_zero_twist():
    s=SharedState({})
    assert s.record_odom([0.,0.,22.],1.,0.,now=10.)
    assert s.record_odom([2.,0.,22.],1.2,0.,now=10.2)
    assert s.motion['speed_mps']==pytest.approx(10.)
    assert s.motion['speed_source']=='measured_odom_position_deltas'
    assert not s.record_odom([999.,0.,22.],1.2,0.,now=11.)
    assert s.odom==[2.,0.,22.]
    assert not s.record_odom([math.nan,0.,22.],1.3,0.,now=11.)
    assert s.health(11.)['odom']['state']=='invalid'


def test_terrain_cruise_slice_does_not_fill_whole_xy_hull(tmp_path,monkeypatch):
    import city_map
    triangles=np.array([[[0.,0.,0.],[100.,0.,30.],[100.,100.,30.]]])
    mesh=dict(name='regional_terrain',triangles=triangles,lo=triangles.min(axis=1),hi=triangles.max(axis=1))
    monkeypatch.setattr(city_map,'load_meshes',lambda p:([mesh],[],1,{}))
    world=tmp_path/'world.world';world.write_text('<sdf><world name="x"/></sdf>')
    d=build_city_map(world,{})
    f=d['features'][0]
    assert min(p[0] for p in f['polygon'])==0
    assert f['cruise_polygons']
    assert min(p[0] for polygon in f['cruise_polygons'] for p in polygon)>70


def test_overlay_preserves_rgb_source_stamp_without_changing_pixels():
    import ast
    tree=ast.parse((ROOT/'landing_detector.py').read_text())
    fn=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='np_rgb_to_img')
    class Message:
        def __init__(self):self.header=SimpleNamespace()
    scope={'np':np,'Image':Message}
    exec(compile(ast.fix_missing_locations(ast.Module(body=[fn],type_ignores=[])),'<image-stamp>','exec'),scope)
    pixels=np.arange(18,dtype=np.uint8).reshape(2,3,3)
    stamp=SimpleNamespace(sec=12,nanosec=300)
    msg=scope['np_rgb_to_img'](pixels,stamp=stamp)
    assert msg.header.stamp is stamp and msg.data==pixels.tobytes()
    assert msg.width==3 and msg.height==2 and msg.encoding=='rgb8'


def test_overlay_fix_does_not_change_landing_decision_ast():
    import ast
    before=ROOT/'artifacts/dashboard_finalization_20261102/before_overlay_stamp_fix/landing_detector.py'
    def process(p):
        tree=ast.parse(p.read_text())
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='LandingDetector')
        fn=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='process')
        for node in ast.walk(fn):
            if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='np_rgb_to_img':
                node.keywords=[k for k in node.keywords if k.arg!='stamp']
            if isinstance(node,ast.Call) and isinstance(node.func,ast.Attribute) and node.func.attr=='publish_status':
                node.args=node.args[:1]
        return ast.dump(fn,include_attributes=False)
    assert process(before)==process(ROOT/'landing_detector.py')


