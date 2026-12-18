import sys,math
sys.path.insert(0,'/home/hyuneun/safe_landing')
import numpy as np
import pytest
from geometric_global_planner import Grid,astar

def test_inserted_high_obstacles_force_detour_and_low_objects_do_not():
    from scenario_navigation import overlay_obstacles
    g=Grid(np.zeros((70,100),bool),(-20.,-35.),1.)
    o=dict(x=20.,y=0.,width=3.,depth=3.,height=30.,ground_z=0.,status='active')
    high=overlay_obstacles(g,[o]);path,status=astar(high,(0,0),(60,0))
    assert status['status']=='OK' and max(abs(path[:,1]))>=4
    assert all(high.segment_free(a,b) for a,b in zip(path[:-1],path[1:]))
    assert not g.blocked.any() # original cached/static geometry untouched
    assert not overlay_obstacles(g,[dict(o,height=12)]).blocked.any()
    assert overlay_obstacles(g,[dict(o,height=12,ground_z=12)]).blocked.any()
    assert not overlay_obstacles(g,[]).blocked.any()

def test_no_path_and_invalid_scenario_are_not_silently_ignored():
    from scenario_navigation import overlay_obstacles
    g=Grid(np.zeros((20,50),bool),(0.,-10.),1.)
    wall=dict(x=20.,y=0.,width=3.,depth=30.,height=30.,ground_z=0.)
    path,status=astar(overlay_obstacles(g,[wall]),(3,0),(40,0));assert path is None
    with pytest.raises(ValueError):overlay_obstacles(g,[dict(wall,height=float('nan'))])

def test_rotation_is_not_progress_and_real_translation_resets_timeout():
    from scenario_navigation import ProgressWatchdog
    w=ProgressWatchdog(timeout=8.,distance=1.)
    assert not w.stalled(0,(0,0))
    assert not w.stalled(7,(0,0))
    assert w.stalled(8,(0,0))
    assert not w.stalled(9,(2,0))
    assert not w.stalled(16,(2,0))
    assert w.stalled(17,(2,0))
