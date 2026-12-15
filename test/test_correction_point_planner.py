#!/usr/bin/env python3
"""Regression tests for the paper-based correction-point parking planner."""

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from clothoid_planner import compute_correction_point  # noqa: E402
from obstacle_aware_planner import build_correction_point_plan  # noqa: E402


def base_params():
    return {
        "wheelbase": 0.190,
        "delta_max_deg": 14.9,
        "ds": 0.01,
        "goal_x": 2.5,
        "goal_y": 1.0,
        "constant_speed_mps": 0.05,
        "correction_clothoid_speed_mps": 0.05,
        # A deliberately slow steering-rate limit gives the compact
        # test geometry enough transition distance to be kinematically feasible.
        "max_steering_rate_deg_s": 0.5,
        "arcRatio": 1.0,
    }


def test_correction_point_reproduces_paper_example():
    result = compute_correction_point(
        initial_x=11.0,
        initial_y=3.5,
        initial_yaw=math.radians(-10.0),
        wheelbase=2.588,
        delta_max_deg=33.0,
        # The paper's correction-point equation uses Vlongi=Vmax=3 m/s,
        # not the separately optimized Vclothoid=0.3 m/s.
        clothoid_speed_mps=3.0,
        max_steering_rate_deg_s=20.0,
    )
    assert math.isclose(result["correction_x"], 8.2, abs_tol=0.05)
    assert math.isclose(result["correction_y"], 4.0, abs_tol=0.02)
    assert abs(result["residual"]) < 1e-6


def test_single_manoeuvre_is_reverse_and_ends_at_relative_goal():
    params = base_params()
    plan, path_x, path_y, path_yaw, search = build_correction_point_plan(
        params, None, (0.0, 0.0, 0.0)
    )
    assert plan["maneuver_count"] == 1
    assert plan["first_segment_direction"] == "reverse"
    assert plan["gear_change_s"] is None
    assert np.all(np.asarray(plan["v"]) <= 1e-9)
    assert search["collision_free"] == 1
    # In the reverse-travel frame, the world goal is behind the vehicle.
    assert math.isclose(float(path_x[-1]), -params["goal_x"], abs_tol=1e-4)
    assert math.isclose(float(path_y[-1]), -params["goal_y"], abs_tol=1e-4)


def test_two_manoeuvres_stop_at_correction_point_then_reverse():
    params = base_params()
    params["goal_x"] = 0.5
    plan, path_x, path_y, path_yaw, search = build_correction_point_plan(
        params, None, (0.0, 0.0, 0.0)
    )
    assert plan["maneuver_count"] == 2
    assert plan["first_segment_direction"] == "forward"
    assert plan["gear_change_s"] is not None
    change_index = int(np.argmin(np.abs(plan["s"] - plan["gear_change_s"])))
    assert math.isclose(float(plan["v"][change_index]), 0.0, abs_tol=1e-12)
    assert np.any(np.asarray(plan["v"][:change_index]) > 0.0)
    assert np.any(np.asarray(plan["v"][change_index + 1:]) < 0.0)
    assert search["collision_free"] == 1


def test_curved_double_clothoid_reaches_both_lateral_sides():
    for lateral_goal in (0.5, -0.5):
        params = base_params()
        params["goal_y"] = lateral_goal
        params["max_steering_rate_deg_s"] = 45.0
        plan, path_x, path_y, _, _ = build_correction_point_plan(
            params, None, (0.0, 0.0, 0.0)
        )
        assert math.isclose(
            float(path_x[-1]), -params["goal_x"], abs_tol=1e-4
        )
        assert math.isclose(
            float(path_y[-1]), -lateral_goal, abs_tol=1e-4
        )
        assert plan["endpoint_error"] < 1e-4
        assert np.all(np.isfinite(path_x))
        assert np.all(np.isfinite(path_y))


def test_initial_yaw_rotates_entire_path_and_goal():
    params = base_params()
    start = (2.0, -1.0, math.pi / 2.0)
    plan, path_x, path_y, path_yaw, _ = build_correction_point_plan(
        params, None, start
    )
    expected_goal_x = (
        start[0]
        + math.sin(start[2]) * params["goal_y"]
        - math.cos(start[2]) * params["goal_x"]
    )
    expected_goal_y = (
        start[1]
        - math.cos(start[2]) * params["goal_y"]
        - math.sin(start[2]) * params["goal_x"]
    )
    assert math.isclose(float(path_x[0]), start[0], abs_tol=1e-8)
    assert math.isclose(float(path_y[0]), start[1], abs_tol=1e-8)
    assert math.isclose(float(path_x[-1]), expected_goal_x, abs_tol=1e-4)
    assert math.isclose(float(path_y[-1]), expected_goal_y, abs_tol=1e-4)
    assert math.isclose(float(path_yaw[0]), start[2], abs_tol=1e-8)
