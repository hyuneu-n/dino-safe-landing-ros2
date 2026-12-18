import sys,ast,json,time
from pathlib import Path
from types import SimpleNamespace as NS
sys.path.insert(0,'/home/hyuneun/safe_landing')
from scenario_navigation import ProgressWatchdog,validated_obstacles

def functions():
    s=Path('/home/hyuneun/safe_landing/mission_controller.py').read_text();tree=ast.parse(s)
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='MissionController')
    methods=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in ['manage_navigation','on_navigation_obstacles','consume_global_goal']]
    scope=dict(math=__import__('math'),time=time,json=json,os=__import__('os'),prepare_goal=object(),CRUISE_ALT=22.,PointStamped=lambda:NS(header=NS(),point=NS()),validated_obstacles=validated_obstacles)
    exec(compile(ast.Module(body=methods,type_ignores=[]),'navigation-methods','exec'),scope);return scope

def test_stalled_flight_stops_without_requesting_a_global_route(monkeypatch):
    scope=functions()
    clock=[0.]
    scope['time']=NS(monotonic=lambda:clock[0])
    c=NS(state='CRUISE',navigation_abort_reason=None,navigation_watchdog=ProgressWatchdog(),
        pos=[0.,0.,22.],heading=0.,command_speed=2.,command_yaw_rate=.5,
        say=lambda *a:None,set_pose=lambda *a,**k:None)
    assert not scope['manage_navigation'](c)
    clock[0]=8.
    assert scope['manage_navigation'](c)
    assert c.state=='ABORTED' and c.command_speed==0.


def test_scene_updates_preserve_the_route_in_cruise():
    scope=functions()
    c=NS(navigation_obstacles=[],obstacle_revision=0,state='CRUISE',
         navigation_pending=False,waypoints=[(0,0),(60,0)],plan_generation=3)
    value=[dict(x=10,y=0,width=2,depth=2,height=30,ground_z=0)]
    scope['on_navigation_obstacles'](c,NS(data=json.dumps(value)))
    assert c.obstacle_revision==1 and not c.navigation_pending
    assert c.waypoints==[(0,0),(60,0)] and c.plan_generation==3


def test_obsolete_scene_route_is_recomputed_before_it_can_apply(monkeypatch):
    scope=functions();monkeypatch.setenv('GLOBAL_PLANNER_WORLD','unused')
    def forbidden():raise AssertionError('Old scene path must not apply')
    submitted=[]
    c=NS(goal_future=NS(done=lambda:True,result=forbidden),goal_request_context=((60.,0.),3),
        goal_obstacle_revision=0,obstacle_revision=1,plan_generation=3,ground_only=False,
        pos=[0.,0.,22.],navigation_obstacles=[],goal_executor=NS(submit=lambda *a:submitted.append(a) or 'new-worker'),
        get_logger=lambda:NS(warn=lambda *a:None))
    scope['consume_global_goal'](c)
    assert c.goal_future=='new-worker' and c.goal_obstacle_revision==1 and len(submitted)==1

