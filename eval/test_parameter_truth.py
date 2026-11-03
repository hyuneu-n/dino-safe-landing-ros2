import unittest
import numpy as np
from eval.validate_planner_parameters import segment_distance,truth_clearance


class ParameterTruthTest(unittest.TestCase):
    def test_crossing_and_collinear_overlap(self):
        self.assertEqual(segment_distance([0,0],[2,2],[0,2],[2,0]),0)
        self.assertEqual(segment_distance([0,0],[2,0],[1,0],[3,0]),0)

    def test_parallel_separation(self):
        self.assertAlmostEqual(segment_distance([0,0],[2,0],[0,.6],[2,.6]),.6)

    def test_box_clearance_and_thin_crossing(self):
        self.assertAlmostEqual(truth_clearance(np.array([[0,1.6],[10,1.6]]),[(5,0,2,2)]),.6)
        self.assertLessEqual(truth_clearance(np.array([[0,0],[10,0]]),[(5.013,0,.002,2)]),0)
