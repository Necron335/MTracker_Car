#!/usr/bin/env python3
"""Small non-ROS regression tests for the clothoid planner."""

import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
from clothoid_planner import build_plan, project_pose_to_path, transform_plan_to_pose  # noqa: E402


class ClothoidPlannerTests(unittest.TestCase):
    def setUp(self):
        self.params = {
            "wheelbase": 0.190,
            "delta_max_deg": 14.9,
            "d0": 0.40,
            "Rmin1": 3.0,
            "Lmin1": 1.0,
            "Larc1": 1.0,
            "turnSign1": 1,
            "Rmin2": 3.0,
            "Lmin2": 1.0,
            "Larc2": 1.0,
            "turnSign2": -1,
            "ds": 0.01,
            "x0": 0.0,
            "y0": 0.0,
            "theta0": 0.0,
            "Vmax": 0.25,
            "Vclothoid": 0.08,
            "ac": 0.15,
            "max_steering_rate_deg_s": 20.0,
        }
        self.plan = build_plan(self.params)

    def test_profile_limits_and_stops(self):
        self.assertAlmostEqual(self.plan["v"][0], 0.0, places=7)
        self.assertAlmostEqual(self.plan["v"][-1], 0.0, places=7)
        self.assertLessEqual(float(np.max(np.abs(self.plan["v"]))), 0.25 + 1e-9)
        self.assertLessEqual(self.plan["max_delta_deg"], 14.9 + 1e-9)
        self.assertTrue(np.any(self.plan["v"] < 0.0))

    def test_path_length(self):
        self.assertAlmostEqual(self.plan["length"], 6.40, places=8)
        self.assertTrue(np.all(np.diff(self.plan["s"]) > 0.0))

    def test_transform_and_start_projection(self):
        pose = (2.0, -1.0, 0.7)
        xw, yw, yaww = transform_plan_to_pose(self.plan, pose)
        self.assertAlmostEqual(float(xw[0]), pose[0], places=8)
        self.assertAlmostEqual(float(yw[0]), pose[1], places=8)
        self.assertAlmostEqual(math.atan2(math.sin(float(yaww[0])-pose[2]),
                                          math.cos(float(yaww[0])-pose[2])), 0.0, places=8)
        s_proj, error, segment = project_pose_to_path(
            pose[0], pose[1], xw, yw, self.plan["s"], 0,
            search_back=0, search_ahead=4)
        self.assertLess(error, 1e-8)
        self.assertAlmostEqual(s_proj, 0.0, places=6)
        self.assertGreaterEqual(segment, 0)

    def test_d0_validation(self):
        bad = dict(self.params)
        bad["d0"] = 0.0
        with self.assertRaisesRegex(ValueError, "d0 >="):
            build_plan(bad)


if __name__ == "__main__":
    unittest.main()
