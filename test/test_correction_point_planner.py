#!/usr/bin/env python3
"""Regression tests for the goal-relative fixed-approach parking planner."""

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from clothoid_planner import compute_correction_point  # noqa: E402
from obstacle_aware_planner import (  # noqa: E402
    CorrectionPointPlanningError,
    build_correction_point_plan,
)


def base_params():
    return {
        "wheelbase": 0.190,
        "delta_max_deg": 14.9,
        "ds": 0.01,
        "goal_x": 10.75,
        "goal_y": -0.5,
        "constant_speed_mps": 0.05,
        "correction_clothoid_speed_mps": 0.05,
        "max_steering_rate_deg_s": 15.8,
        "arcRatio": 1.0,
    }


def test_correction_point_reproduces_paper_example():
    result = compute_correction_point(
        initial_x=11.0,
        initial_y=3.5,
        initial_yaw=math.radians(-10.0),
        wheelbase=2.588,
        delta_max_deg=33.0,
        clothoid_speed_mps=0.3,
        max_steering_rate_deg_s=20.0,
    )
    assert math.isclose(result["correction_x"], 8.2, abs_tol=0.05)
    assert math.isclose(result["correction_y"], 4.0, abs_tol=0.02)
    assert abs(result["residual"]) < 1e-6


def test_single_manoeuvre_uses_goal_fixed_approach_point():
    params = base_params()
    plan, path_x, path_y, path_yaw, search = build_correction_point_plan(
        params, None, (0.0, 0.0, 0.0)
    )
    assert plan["maneuver_count"] == 1
    assert plan["first_segment_direction"] == "reverse"
    assert plan["gear_change_s"] is None
    assert np.all(np.asarray(plan["v"]) <= 1e-9)
    assert search["collision_free"] == 1
    assert math.isclose(float(path_x[0]), 0.0, abs_tol=1e-8)
    assert math.isclose(float(path_y[0]), 0.0, abs_tol=1e-8)
    assert math.isclose(float(path_x[-1]), -params["goal_x"], abs_tol=1e-4)
    assert math.isclose(float(path_y[-1]), -params["goal_y"], abs_tol=1e-4)

    correction = plan["correction_point"]
    assert math.isclose(
        correction["offset_from_goal_x"],
        -correction["approach_offset_x"],
        abs_tol=1e-12,
    )
    assert math.isclose(
        correction["offset_from_goal_y"],
        -correction["approach_offset_y"],
        abs_tol=1e-12,
    )
    assert correction["approach_offset_y"] < 0.0


def test_two_manoeuvres_go_forward_to_fixed_approach_then_reverse():
    params = base_params()
    params["goal_x"] = 0.5
    params["goal_y"] = -0.2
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


def test_fixed_approach_and_clothoids_work_on_both_lateral_sides():
    for lateral_goal in (0.5, -0.5):
        params = base_params()
        params["goal_y"] = lateral_goal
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
        # Fixed approach offset magnitude is independent of the start pose.
        assert math.isclose(
            abs(plan["correction_point"]["approach_offset_y"]),
            0.225,
            abs_tol=1e-9,
        )


def test_all_rejected_candidates_are_returned_for_rviz_diagnostics():
    params = base_params()
    params.update(
        {
            "goal_x": 1.75,
            "goal_y": -0.2,
            "max_steering_rate_deg_s": 0.1,
        }
    )
    empty_obstacles = {"frame_id": "odom", "rectangles": []}

    try:
        build_correction_point_plan(
            params,
            empty_obstacles,
            (0.0, 0.0, math.pi),
            arc_ratio_min=0.10,
            arc_ratio_max=3.00,
            arc_ratio_step=0.05,
        )
    except CorrectionPointPlanningError as exc:
        assert len(exc.diagnostic_paths) > 0
        assert exc.correction_point_world is not None
        assert exc.goal_world is not None
        for candidate in exc.diagnostic_paths:
            assert len(candidate["x"]) == len(candidate["y"])
            assert len(candidate["x"]) > 2
            assert np.all(np.isfinite(candidate["x"]))
            assert np.all(np.isfinite(candidate["y"]))
            assert candidate["reason_code"] in {
                "steering_limit",
                "collision",
                "steering_and_collision",
            }
    else:
        raise AssertionError("This test geometry should be rejected")


def test_fixed_approach_offset_does_not_depend_on_start_pose():
    params = base_params()
    first, *_ = build_correction_point_plan(
        params, None, (0.0, 0.0, 0.0)
    )
    second, *_ = build_correction_point_plan(
        params, None, (3.0, -2.0, math.radians(70.0))
    )
    first_point = first["correction_point"]
    second_point = second["correction_point"]

    assert math.isclose(
        first_point["approach_offset_x"],
        second_point["approach_offset_x"],
        abs_tol=1e-10,
    )
    assert math.isclose(
        first_point["approach_offset_y"],
        second_point["approach_offset_y"],
        abs_tol=1e-10,
    )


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
