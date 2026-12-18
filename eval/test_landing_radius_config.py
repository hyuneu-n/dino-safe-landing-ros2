import os,subprocess,sys

def test_demo_radius_is_explicit_and_still_bounded():
    code='from landing_policy import target_allowed; assert target_allowed((5,0,.35),(0,0)); assert not target_allowed((7,0,.35),(0,0))'
    subprocess.run([sys.executable,'-c',code],env={**os.environ,'LANDING_GOAL_RADIUS_M':'6'},check=True)

def test_wider_search_crop_includes_safe_ground_outside_center_obstacle():
    code='''import numpy as np
from landing_surface_policy import surface_candidates
h,w=240,320;fy=fx=190.;distance=12.
yy,xx=np.indices((h,w));d=np.full((h,w),distance)
d[((xx-w/2)**2+(yy-h/2)**2)**.5 < 4.5*fx/distance]=9.
assert surface_candidates(d,(0,0,12.12,0),(0,0),fx,fy)
'''
    subprocess.run([sys.executable,'-c',code],env={**os.environ,'LANDING_GOAL_RADIUS_M':'6'},check=True)
