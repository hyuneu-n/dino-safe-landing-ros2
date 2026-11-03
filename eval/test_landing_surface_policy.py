import unittest
import numpy as np
from landing_surface_policy import erode_disk,surface_candidates,locked_surface_observed,certified_anchor


class SurfacePolicyTests(unittest.TestCase):
    def setUp(self):
        self.depth=np.full((100,120),9.88)
        self.pose=(0.,0.,10.,0.)

    def test_disk_erosion_matches_brute_force(self):
        mask=np.random.default_rng(4).random((13,15))>.08
        for radius in (0,1,2,3):
            expected=np.zeros_like(mask)
            for y in range(13):
                for x in range(15):
                    expected[y,x]=all(0<=y+dy<13 and 0<=x+dx<15 and mask[y+dy,x+dx]
                        for dy in range(-radius,radius+1) for dx in range(-radius,radius+1)
                        if dx*dx+dy*dy<=radius*radius)
            np.testing.assert_array_equal(erode_disk(mask,radius),expected)

    def test_flat_ground_has_goal_candidate(self):
        candidates=surface_candidates(self.depth,self.pose,(0.,0.),100.,100.)
        self.assertTrue(candidates)
        self.assertLess(abs(candidates[0][0]-60),2)
        self.assertLess(abs(candidates[0][1]-50),2)

    def test_hole_and_protrusion_cannot_be_inside_footprint(self):
        for value in (np.nan,8.):
            self.depth[50,60]=value
            for u,v,_,_ in surface_candidates(self.depth,self.pose,(0.,0.),100.,100.):
                self.assertGreater((u-60)**2+(v-50)**2,11**2)

    def test_roof_and_incomplete_view_are_not_candidates(self):
        self.assertFalse(surface_candidates(np.full((100,120),7.),self.pose,(0.,0.),100.,100.))
        self.assertFalse(surface_candidates(np.full((10,10),1.),(0.,0.,1.12,0.),(0.,0.),100.,100.))

    def test_lock_requires_consistent_current_visible_depth(self):
        pose=(0.,0.,1.,0.)
        depth=np.full((100,120),.88)
        self.assertTrue(locked_surface_observed(depth,pose,(0.,0.,.3),100.,100.))
        for value in (np.nan,np.inf,.5):
            depth[50,60]=value
            self.assertFalse(locked_surface_observed(depth,pose,(0.,0.,.3),100.,100.))

    def test_raised_origin_does_not_change_observed_plane(self):
        self.assertTrue(locked_surface_observed(np.full((100,120),.88),(0.,0.,1.,0.),(0.,0.,.35),100.,100.,origin_clearance=.35))

    def test_yaw_rotated_ground_still_admitted(self):
        self.assertTrue(surface_candidates(self.depth,(0.,0.,10.,1.2),(.3,.4),100.,100.))

    def test_anchor_must_be_an_actually_certified_target(self):
        observed=[(0.,0.,.3),(.2,0.,.3)]
        self.assertEqual(certified_anchor((.2,0.,.3),observed),observed[1])
        self.assertIsNone(certified_anchor((.1,0.,.3),observed))
        self.assertIsNone(certified_anchor((np.nan,0.,.3),observed))

    def test_full_observation_cannot_use_clipped_disk(self):
        depth=np.full((100,120),.88)
        self.assertFalse(locked_surface_observed(depth,(0.,0.,1.,0.),(0.,0.,.3),100.,100.,require_full=True))


if __name__=='__main__':unittest.main()
