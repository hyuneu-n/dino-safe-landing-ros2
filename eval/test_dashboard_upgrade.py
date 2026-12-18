import sys,time,threading
from pathlib import Path
import numpy as np
import pytest
sys.path[:0]=['/home/hyuneun/safe_landing','/home/hyuneun/safe_landing/dashboard']
from ground_policy import GroundPolicy
from telemetry import SharedState
from ground_service import GroundService

def policy():
    t=np.array([[[-100,-100,0],[100,-100,0],[100,100,0]],[[-100,-100,0],[100,100,0],[-100,100,0]]])
    return GroundPolicy(t,[dict(polygon=[[-5,-5],[5,-5],[5,5],[-5,5]],z_max=30)],[-90,-90,90,90])

def test_nearby_search_never_chooses_roof_and_preserves_requested_point():
    p=policy();g=p.resolve(0,0)
    assert g['requested_xy']==[0.,0.] and 0<g['offset_m']<=20
    assert p.validate(g['x'],g['y'])['z']==0
    assert p.resolve(30,30)['offset_m']==0
    for xy in [(float('nan'),0),(True,0),(500,500)]:
        with pytest.raises(ValueError):p.resolve(*xy)

def test_preview_confirmation_keeps_request_bound_but_dispatches_approach_point():
    s=SharedState({},city={'world_sha256':'test'});s.route={'ground_only':True,'world_sha256':'test'}
    s.mission='IDLE';s.odom=[-20,-20,5];s.odom_time=time.monotonic();s.touch('mission')
    svc=GroundService('unused',s.city,s,policy=policy(),planner=lambda w,a,b:(None,np.array([a,b]),{'status':'OK'}))
    r=svc.preview({'x':0,'y':0})
    assert r['destination']['offset_m']>0
    with pytest.raises(ValueError):svc.confirm({'x':1,'y':0,'token':r['token']})
    g=svc.confirm({'x':0,'y':0,'token':r['token']})
    assert [g['x'],g['y']]!=[0,0]

def test_events_are_server_observations_bounded_and_deduplicated():
    s=SharedState({});s.observe_mission('CRUISE');s.observe_mission('CRUISE')
    s.observe_mission('ABORTED — HOLD_POSITION')
    rows=s.snapshot()['events']
    assert len(rows)==2 and rows[-1]['phase']=='ABORTED'
    assert all(r['time']>0 and r['id']>0 for r in rows)
    assert '착륙' in rows[-1]['message'] or '중단' in rows[-1]['message']
    for i in range(250):s.record_event('test',str(i))
    assert len(s.snapshot()['events'])==200

def test_ground_visual_paving_height_is_used_but_roofs_are_not():
    t=np.array([[[-100,-100,-.035],[100,-100,-.035],[100,100,-.035]],[[-100,-100,-.035],[100,100,-.035],[-100,100,-.035]]])
    paving=t.copy();paving[:,:,2]=.12
    roof=t.copy();roof[:,:,2]=4
    p=GroundPolicy(t,[],[-90,-90,90,90],ground_visuals=np.concatenate([paving,roof]))
    assert p.height(20,20)==pytest.approx(.12)
