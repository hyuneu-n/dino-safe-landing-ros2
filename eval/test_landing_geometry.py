import unittest
import numpy as np
from landing_geometry import landing_origin_z, pose_at_depth_time


class LandingGeometryTest(unittest.TestCase):
    def test_depth_pairs_with_capture_time_not_latest_descending_pose(self):
        history=[(1.,(0,0,12.)),(1.5,(0,0,11.7))]
        matched=pose_at_depth_time(history,1.01)
        self.assertEqual(matched,(0,0,12.))
        d=np.full((240,320),11.74,np.float32)
        self.assertAlmostEqual(landing_origin_z(d,320,240,matched[2]),.44,places=5)
        self.assertIsNone(pose_at_depth_time(history,.8))

    def test_raised_mcdonalds_pad(self):
        d = np.full((240,320),12-.12-.14,np.float32)
        self.assertAlmostEqual(landing_origin_z(d,320,240,12),.44,places=5)

    def test_flat_ground_and_pixel_selected_surface(self):
        d=np.full((240,320),11.88,np.float32)
        self.assertAlmostEqual(landing_origin_z(d,320,240,12),.3,places=5)
        d[58:63,78:83]=11.38
        self.assertAlmostEqual(landing_origin_z(d,160,120,12),.8,places=5)

    def test_no_depth_does_not_fall_back_to_zero_ground(self):
        d=np.full((240,320),np.inf,np.float32)
        self.assertIsNone(landing_origin_z(d,320,240,12))
        self.assertIsNone(landing_origin_z(None,320,240,12))
