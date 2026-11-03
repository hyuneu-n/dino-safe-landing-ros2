"""Execute the actual controller methods without ROS transport/Gazebo.

AST extraction avoids importing ROS in core unit tests; these are explicitly
unit tests, not callback transport or end-to-end sensor evidence.
"""
import ast
import json
import math
from pathlib import Path
from types import SimpleNamespace,MethodType
import unittest
import numpy as np
from landing_policy import target_allowed,observed_target_medoid,fresh,LANDING_HOLD_TIMEOUT_SEC


def controller(now=20.):
    path=Path(__file__).resolve().parents[1]/'mission_controller.py'
    cls=next(n for n in ast.parse(path.read_text()).body if isinstance(n,ast.ClassDef) and n.name=='MissionController')
    names={'tick','on_target','on_landing_status','on_front_depth'}
    methods=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in names]
    namespace=dict(np=np,math=math,json=json,PointStamped=SimpleNamespace,
                   target_allowed=target_allowed,observed_target_medoid=observed_target_medoid,fresh=fresh,
                   LANDING_HOLD_TIMEOUT_SEC=LANDING_HOLD_TIMEOUT_SEC,
                   ENABLE_INTRUDER_DEMO=False,COMMIT_ALT=.7,SPEED_DESCEND=.6,RE_ALIGN_DIST=.7)
    exec(compile(ast.Module(body=methods,type_ignores=[]),str(path),'exec'),namespace)
    obj=SimpleNamespace(state='DESCEND',pos=[0.,0.,5.],heading=0.,target_xy=(0.,0.),landing_target=(0.,0.,.3),
                        landing_source_valid=True,landing_target_valid=True,landing_status_time=now,
                        landing_target_time=now,landing_hold_start=None,descend_committed=True,
                        intruder_active=False,scan_targets=[],front_depth_stamp=None,front_depth_time=None,
                        local_plan_target=(4,0),latest_plan='cached',last_plan_time=now,
                        planner_cfg=SimpleNamespace(min_depth_m=.3,vertical_min_fraction=.25,vertical_max_fraction=.75),
                        commands=[],statuses=[],steps=[],now=now)
    obj.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(obj.now*1e9)))
    obj.get_logger=lambda:SimpleNamespace(error=lambda _:None,warn=lambda _:None,info=lambda _:None)
    obj.say=lambda s:obj.statuses.append(s)
    obj.publish_landing_anchor=lambda:None
    obj.set_pose=lambda *pos,**kw:obj.commands.append(tuple(pos))
    obj.step_toward=lambda *args,**kw:obj.steps.append(args) or False
    for name in names:setattr(obj,name,MethodType(namespace[name],obj))
    return obj


class MissionGuardTest(unittest.TestCase):
    def test_stale_sensor_holds_even_after_commit(self):
        obj=controller();obj.landing_status_time=17.
        obj.tick()
        self.assertEqual(obj.commands,[(0.,0.,5.)]);self.assertEqual(obj.steps,[])
        self.assertIn('HOLD',obj.statuses[-1])

    def test_outside_cached_goal_cannot_descend(self):
        obj=controller();obj.landing_target=(3.,0.,.3)
        obj.tick();self.assertEqual(obj.steps,[])

    def test_timeout_aborts_not_lands(self):
        obj=controller();obj.landing_source_valid=False;obj.landing_hold_start=-11.
        obj.tick();self.assertEqual(obj.state,'ABORTED');self.assertEqual(obj.steps,[])

    def test_invalid_target_clears_pending_scan_and_does_not_replace(self):
        obj=controller();obj.scan_targets=[(19.,(0,0,.3))]
        msg=SimpleNamespace(header=SimpleNamespace(frame_id='world'),point=SimpleNamespace(x=3.,y=0.,z=.3))
        obj.on_target(msg)
        self.assertFalse(obj.landing_target_valid);self.assertEqual(obj.scan_targets,[])
        self.assertEqual(obj.landing_target,(0.,0.,.3))

    def test_no_safe_status_revokes_cached_target(self):
        obj=controller();obj.on_landing_status(SimpleNamespace(data=json.dumps({'status':'NO_SAFE_TARGET'})))
        obj.tick();self.assertEqual(obj.steps,[]);self.assertFalse(obj.landing_target_valid)

    def test_valid_fresh_target_can_descend(self):
        obj=controller();obj.tick();self.assertEqual(len(obj.steps),1)

    def test_duplicate_frame_no_refresh_and_invalid_frame_revokes_plan(self):
        obj=controller()
        def frame(stamp,value):
            return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=stamp,nanosec=0)),
                                   encoding='32FC1',is_bigendian=False,width=32,height=24,step=128,
                                   data=np.full((24,32),value,np.float32).tobytes())
        obj.on_front_depth(frame(1,80.));obj.now=25.
        obj.on_front_depth(frame(1,80.));self.assertEqual(obj.front_depth_time,20.)
        obj.on_front_depth(frame(2,np.nan));self.assertIsNone(obj.local_plan_target)
        self.assertIsNone(obj.latest_plan);self.assertEqual(obj.last_plan_time,-math.inf)
