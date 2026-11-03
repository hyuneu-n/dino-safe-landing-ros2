"""Extract actual callback: pending work must not bypass source/goal guards."""
import ast,json,math,time,unittest
from types import SimpleNamespace,MethodType
from pathlib import Path
import numpy as np

def controller():
    path=Path(__file__).resolve().parents[1]/'mission_controller.py'
    cls=next(n for n in ast.parse(path.read_text()).body if isinstance(n,ast.ClassDef) and n.name=='MissionController')
    function=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='compute_local_plan')
    ns=dict(np=np,json=json,math=math,time=time,LOCAL_PLANNER_ALGORITHM='velocity_rollout',
            LOCAL_PLANNER_REPLAN_SEC=.25,LOCAL_PLANNER_SENSOR_TIMEOUT_SEC=.8,String=lambda **kw:SimpleNamespace(**kw))
    exec(compile(ast.Module(body=[function],type_ignores=[]),str(path),'exec'),ns)
    o=SimpleNamespace(front_depth=np.ones((10,10)),front_depth_time=20.,front_depth_valid=True,latest_plan='cached',
        last_plan_time=19.8,local_plan_target=(1,0),local_plan_yaw=0.,plan_reference=(5,6,.1),plan_generation=2,
        plan_future=SimpleNamespace(done=lambda:False),plan_context=dict(goal=(10,0),generation=2,submitted=20.),pos=[0.,0.,22.],records=[])
    o.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=20_000_000_000,to_msg=lambda:None))
    o.pub_plan_status=SimpleNamespace(publish=lambda _:None);o._log_plan=lambda r:o.records.append(r)
    o.compute_local_plan=MethodType(ns['compute_local_plan'],o)
    return o

class AsyncGuardTests(unittest.TestCase):
    def test_pending_keeps_published_reference(self):
        o=controller();self.assertEqual(o.compute_local_plan((10,0)),'cached');self.assertEqual(o.plan_reference,(5,6,.1))
    def test_invalid_latest_sensor_revokes_pending_cache(self):
        o=controller();o.front_depth_valid=False
        self.assertIsNone(o.compute_local_plan((10,0)));self.assertIsNone(o.latest_plan)
    def test_stale_source_holds_even_if_worker_is_pending(self):
        o=controller();o.front_depth_time=19.
        self.assertIsNone(o.compute_local_plan((10,0)))
    def test_epoch_goal_or_age_mismatch_discards_result(self):
        for key,value in (('generation',1),('submitted',19.)):
            o=controller();o.plan_context[key]=value;o.plan_future=SimpleNamespace(done=lambda:True)
            self.assertIsNone(o.compute_local_plan((10,0)));self.assertIsNone(o.latest_plan)
    def test_changed_goal_keeps_short_verified_cache_until_new_plan(self):
        o=controller();o.plan_context['goal']=(9,0);o.plan_future=SimpleNamespace(done=lambda:True)
        self.assertEqual(o.compute_local_plan((10,0)),'cached')
    def test_long_worker_does_not_extend_old_plan_indefinitely(self):
        o=controller();o.last_plan_time=19.4
        self.assertIsNone(o.compute_local_plan((10,0)))

if __name__=='__main__':unittest.main()
