import math
import unittest
from eval.flight_view_camera import smooth_angle
from eval.record_planner_delivery import render,consistent_plan
from PIL import Image


class FlightViewTest(unittest.TestCase):
    def rollout_record(self):
        import numpy as np
        from geometric_rollout_planner import plan_rollout
        from local_path_planner import PlannerConfig
        p=plan_rollout(np.full((48,64),80.),(20,5),PlannerConfig()).selected
        return dict(algorithm='velocity_rollout',horizon=2,prediction_horizon_sec=1.,
            position=[0,0,22],yaw_deg=0,current_speed_mps=0,current_yaw_rate_rps=0,
            selected_path_world=p.points_xy.tolist(),selected_trajectory_world=p.trajectory_xy.tolist(),
            execution_velocity_command=list(p.command),execution_target_world=p.motion_states[1,:2].tolist())

    def test_rollout_evidence_uses_time_and_next_integrated_pose(self):
        self.assertTrue(consistent_plan(self.rollout_record()))

    def test_milestone_is_not_a_next_pose_command(self):
        r=self.rollout_record();r['execution_target_world']=r['selected_path_world'][1]
        self.assertFalse(consistent_plan(r))

    def test_missing_curved_samples_rejected(self):
        r=self.rollout_record();r['selected_trajectory_world'].pop()
        self.assertFalse(consistent_plan(r))

    def test_wraparound_uses_short_turn(self):
        value=smooth_angle(math.radians(179),math.radians(-179),.1)
        self.assertAlmostEqual(value,math.radians(181))

    def test_camera_does_not_jump_at_waypoint(self):
        value=smooth_angle(0,math.radians(98),1/30)
        self.assertAlmostEqual(value,math.radians(2))

    def test_hud_does_not_cover_bottom_center_airframe(self):
        image=Image.new('RGB',(960,600),(220,30,10))
        result=render(image,{'wall':0,'mission':'CRUISE','odom':[0,0,22],
                      'planning':{'status':'OK','position':[0,0,22],
                        'selected_path_world':[[0,0,22],[4,0,22],[8,0,22]]}},30,0)
        self.assertEqual(result.getpixel((480,650)),(220,30,10))
        self.assertEqual(result.getpixel((480,500)),(220,30,10))
