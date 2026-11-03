"""Actual detector callback unit tests, without ROS message transport."""
import ast
from pathlib import Path
from types import SimpleNamespace,MethodType
from collections import deque
import unittest
import numpy as np
from landing_policy import target_allowed
from landing_surface_policy import certified_anchor

def detector():
    p=Path(__file__).resolve().parents[1]/'landing_detector.py'
    cls=next(n for n in ast.parse(p.read_text()).body if isinstance(n,ast.ClassDef) and n.name=='LandingDetector')
    names={'on_executed_target','on_click_point'}
    methods=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in names]
    ns=dict(np=np,PointStamped=SimpleNamespace,target_allowed=target_allowed,certified_anchor=certified_anchor)
    exec(compile(ast.Module(body=methods,type_ignores=[]),str(p),'exec'),ns)
    o=SimpleNamespace(target_xy=np.array([0.,0.]),certificates=deque([(0.,0.,.3),(.2,0.,.3)]),
                      executed_target=None,executed_target_time=None,lock_started=3.)
    o.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=20_000_000_000))
    o.get_logger=lambda:SimpleNamespace(info=lambda _:None)
    for name in names:setattr(o,name,MethodType(ns[name],o))
    return o

def message(x,y=0.,z=.3,frame='world'):
    return SimpleNamespace(header=SimpleNamespace(frame_id=frame),point=SimpleNamespace(x=x,y=y,z=z))

class DetectorAnchorTests(unittest.TestCase):
    def test_execution_is_not_a_goal_change(self):
        o=detector();o.on_executed_target(message(.2))
        np.testing.assert_array_equal(o.target_xy,[0.,0.])
        self.assertEqual(o.executed_target,(.2,0.,.3));self.assertEqual(o.executed_target_time,20.)

    def test_unobserved_wrong_frame_or_outside_goal_is_not_authorized(self):
        for m in (message(.1),message(0.,frame='camera'),message(3.),message(np.nan)):
            o=detector();o.on_executed_target(m);self.assertIsNone(o.executed_target_time)

    def test_real_goal_change_revokes_certificates(self):
        o=detector();o.on_executed_target(message(.2));o.on_click_point(message(4.))
        self.assertEqual(len(o.certificates),0);self.assertIsNone(o.executed_target)

if __name__=='__main__':unittest.main()
