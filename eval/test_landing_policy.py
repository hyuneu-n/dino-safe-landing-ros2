import unittest
import numpy as np
from landing_policy import (target_allowed,observed_target_medoid,fresh,goal_mask,safe_representatives,
                            world_from_pixel,pixel_from_world)


class LandingPolicyTest(unittest.TestCase):
    def test_bounds_and_invalid_targets(self):
        self.assertTrue(target_allowed((1.5,0,.3),(0,0)))
        self.assertFalse(target_allowed((1.5001,0,.3),(0,0)))
        self.assertFalse(target_allowed((float('nan'),0,.3),(0,0)))
        self.assertFalse(target_allowed((0,0,float('inf')),(0,0)))

    def test_medoid_is_observed_not_invented(self):
        targets=[(1,0,.3),(0,1,.6),(-1,0,.9)]
        self.assertIn(observed_target_medoid(targets),targets)

    def test_stale_or_future_is_not_ready(self):
        self.assertTrue(fresh(5,4))
        self.assertFalse(fresh(5,2.9))
        self.assertFalse(fresh(5,None))
        self.assertFalse(fresh(5,6))

    def test_hole_not_selected_as_centroid(self):
        mask=np.ones((9,9),bool);mask[3:6,3:6]=False
        representatives=safe_representatives(mask,(4,4))
        self.assertEqual(len(representatives),1)
        u,v,_=representatives[0]
        self.assertTrue(mask[v,u])
        self.assertNotEqual((u,v),(4,4))

    def test_goal_disk_and_representatives(self):
        mask=goal_mask((100,100),(5,8,12),10,(5,8),100,100)
        for u,v,_ in safe_representatives(mask,(50,50)):
            wx=5+(50-v)/100*10;wy=8+(50-u)/100*10
            self.assertTrue(target_allowed((wx,wy,.3),(5,8)))

    def test_yaw_projection_round_trip(self):
        pose=(12.,-8.,22.,np.pi/2)
        world=world_from_pixel(280,190,10.,pose,380.,380.)
        np.testing.assert_allclose(pixel_from_world(world,10.,pose,380.,380.),(280,190))
        self.assertLess(world[0],pose[0]);self.assertGreater(world[1],pose[1])
