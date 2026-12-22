#!/usr/bin/env python3
"""Regression tests for the goal-relative fixed-approach parking planner."""

import math
import sys
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from clothoid_planner import (  # noqa: E402
    calculate_double_clothoid_params,
    compute_correction_point,
    project_pose_to_path,
)
from obstacle_aware_planner import (  # noqa: E402
    CorrectionPointPlanningError,
    _minimum_straight_approach_distance,
    build_correction_point_plan,
    build_paper_correction_point_plan,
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


def test_projection_can_be_locked_to_reverse_branch_at_gear_change_cusp():
    # Forward approach runs from x=0 to x=1.0; the reverse path then returns
    # from the same cusp toward lower x. At the cusp a nearest-point search
    # across both legs can tie and select the already completed forward leg.
    path_x = np.array([0.0, 0.5, 1.0, 0.9, 0.8], dtype=float)
    path_y = np.array([0.0, 0.0, 0.0, 0.02, 0.04], dtype=float)
    path_s = np.array([0.0, 0.5, 1.0, 1.1, 1.2], dtype=float)
    pose_x, pose_y = 1.0, 0.0

    _, _, unrestricted_segment = project_pose_to_path(
        pose_x,
        pose_y,
        path_x,
        path_y,
        path_s,
        last_segment=2,
        search_back=2,
        search_ahead=2,
    )
    projected_s, _, reverse_segment = project_pose_to_path(
        pose_x,
        pose_y,
        path_x,
        path_y,
        path_s,
        last_segment=2,
        search_back=0,
        search_ahead=2,
    )

    # At the shared cusp, the unrestricted nearest-point search selects the
    # earlier forward segment on an exact tie. Gear-aware search starts at
    # segment 2 and therefore stays on the reverse clothoid leg.
    assert unrestricted_segment == 1
    assert reverse_segment == 2
    assert math.isclose(projected_s, path_s[2], abs_tol=1e-12)


def paper_params():
    params = base_params()
    params.update(
        {
            "goal_x": -0.65,
            "goal_y": 0.6,
            "constant_speed_mps": 0.05,
            "correction_clothoid_speed_mps": 0.05,
            "max_steering_rate_deg_s": 15.8,
        }
    )
    return params


def test_paper_planner_keeps_goal_fixed_when_initial_yaw_changes():
    params = paper_params()
    first = build_paper_correction_point_plan(
        params,
        None,
        (0.0, 0.0, math.radians(160.0)),
        parking_yaw_deg=180.0,
        arc_ratio_min=1.0,
        arc_ratio_max=3.0,
        arc_ratio_step=0.25,
        approach_search_max_m=3.0,
    )
    second = build_paper_correction_point_plan(
        params,
        None,
        (0.0, 0.0, math.radians(200.0)),
        parking_yaw_deg=180.0,
        arc_ratio_min=1.0,
        arc_ratio_max=3.0,
        arc_ratio_step=0.25,
        approach_search_max_m=3.0,
    )

    first_goal = first[0]["goal_world"]
    second_goal = second[0]["goal_world"]
    assert math.isclose(first_goal["x"], second_goal["x"], abs_tol=1e-10)
    assert math.isclose(first_goal["y"], second_goal["y"], abs_tol=1e-10)
    assert math.isclose(first_goal["x"], -0.65, abs_tol=1e-8)
    assert math.isclose(first_goal["y"], 0.60, abs_tol=1e-8)


def test_paper_planner_drives_straight_on_initial_heading_then_ends_parallel_to_slot():
    params = paper_params()
    start_yaw = math.radians(160.0)
    plan, path_x, path_y, path_yaw, search = build_paper_correction_point_plan(
        params,
        None,
        (0.0, 0.0, start_yaw),
        parking_yaw_deg=180.0,
        arc_ratio_min=1.0,
        arc_ratio_max=3.0,
        arc_ratio_step=0.25,
        approach_search_max_m=3.0,
    )

    assert plan["planning_mode"] == "paper_correction"
    assert plan["first_segment_direction"] == "forward"
    assert plan["maneuver_count"] == 2
    assert plan["gear_change_s"] is not None
    assert abs(plan["initial_yaw_error_deg"] + 20.0) < 1e-6

    correction = plan["correction_point"]
    dx = correction["world_x"] - path_x[0]
    dy = correction["world_y"] - path_y[0]
    lateral = -math.sin(start_yaw) * dx + math.cos(start_yaw) * dy
    assert abs(lateral) < 0.002

    correction_index = int(
        np.argmin(
            np.hypot(
                path_x - correction["world_x"],
                path_y - correction["world_y"],
            )
        )
    )
    assert correction_index > 0
    assert np.allclose(path_yaw[:correction_index + 1], start_yaw, atol=1e-8)
    assert np.allclose(plan["delta"][:correction_index + 1], 0.0, atol=1e-8)
    assert plan["v"][correction_index - 1] > 0.0
    assert math.isclose(float(plan["v"][correction_index]), 0.0, abs_tol=1e-12)
    assert np.all(plan["v"][correction_index + 1:] < 0.0)

    assert math.isclose(float(path_x[-1]), plan["goal_world"]["x"], abs_tol=0.005)
    assert math.isclose(float(path_y[-1]), plan["goal_world"]["y"], abs_tol=0.005)
    final_heading_error = math.atan2(
        math.sin(float(path_yaw[-1]) - math.pi),
        math.cos(float(path_yaw[-1]) - math.pi),
    )
    assert abs(final_heading_error) < math.radians(0.25)
    assert plan["max_delta_deg"] <= params["delta_max_deg"] + 1e-6
    assert plan["max_steering_rate_deg_s"] <= params["max_steering_rate_deg_s"] + 1e-6
    assert search["collision_free"] >= 1


def test_paper_planner_rejects_initial_heading_beyond_twenty_degrees():
    params = paper_params()
    try:
        build_paper_correction_point_plan(
            params,
            None,
            (0.0, 0.0, math.radians(157.0)),
            parking_yaw_deg=180.0,
            approach_search_max_m=3.0,
        )
    except ValueError as exc:
        assert "within +/-20 deg" in str(exc)
    else:
        raise AssertionError("A 23 degree initial heading error must be rejected")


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


def test_direct_reverse_is_preferred_when_one_manoeuvre_is_feasible():
    params = base_params()
    plan, path_x, path_y, path_yaw, search = build_correction_point_plan(
        params, None, (0.0, 0.0, 0.0)
    )
    assert plan["planning_mode"] == "direct"
    assert plan["maneuver_count"] == 1
    assert plan["first_segment_direction"] == "reverse"
    assert plan["gear_change_s"] is None
    assert plan["correction_point"] is None
    assert np.all(np.asarray(plan["v"]) <= 1e-9)
    assert search["collision_free"] >= 1
    assert search["candidates_tested"] == 9
    assert math.isclose(float(path_x[0]), 0.0, abs_tol=1e-8)
    assert math.isclose(float(path_y[0]), 0.0, abs_tol=1e-8)
    assert math.isclose(float(path_x[-1]), -params["goal_x"], abs_tol=1e-4)
    assert math.isclose(float(path_y[-1]), -params["goal_y"], abs_tol=1e-4)


def test_fallback_uses_a_straight_reverse_approach_to_a_point_behind_robot():
    params = base_params()
    params["goal_x"] = 10.75
    params["goal_y"] = -0.5
    params["max_steering_rate_deg_s"] = 100.0

    # Force the direct candidates to fail so this test isolates fallback
    # geometry. The real generator is still used for the fallback curves.
    from obstacle_aware_planner import build_plan as real_build_plan

    def reject_direct_candidates(candidate_params, enforce_vehicle_limits=True):
        is_direct = (
            math.isclose(float(candidate_params["xf"]), params["goal_x"])
            and math.isclose(float(candidate_params["yf"]), params["goal_y"])
        )
        if is_direct:
            raise ValueError("forced direct-candidate rejection for test")
        return real_build_plan(
            candidate_params,
            enforce_vehicle_limits=enforce_vehicle_limits,
        )

    with patch(
        "obstacle_aware_planner.build_plan",
        side_effect=reject_direct_candidates,
    ):
        plan, path_x, path_y, path_yaw, search = build_correction_point_plan(
            params, None, (0.0, 0.0, 0.0)
        )

    assert plan["planning_mode"] == "straight_approach"
    assert plan["maneuver_count"] == 1
    assert plan["first_segment_direction"] == "reverse"
    assert plan["gear_change_s"] is None
    correction = plan["correction_point"]
    assert correction["world_x"] < 0.0
    assert math.isclose(correction["world_y"], 0.0, abs_tol=1e-9)
    assert correction["offset_from_start_x_m"] < 0.0
    assert math.isclose(
        correction["offset_from_start_y_m"], 0.0, abs_tol=1e-12
    )
    correction_index = int(
        np.argmin(
            np.hypot(
                path_x - correction["world_x"],
                path_y - correction["world_y"],
            )
        )
    )
    assert correction_index > 0
    assert math.isclose(
        float(path_x[correction_index]),
        correction["world_x"],
        abs_tol=1e-4,
    )
    assert math.isclose(float(path_y[correction_index]), 0.0, abs_tol=1e-4)
    assert np.allclose(path_y[:correction_index + 1], 0.0, atol=1e-8)
    assert np.allclose(path_yaw[:correction_index + 1], 0.0, atol=1e-8)
    assert np.all(np.asarray(plan["v"]) < 0.0)
    required_radius = (
        params["wheelbase"] / math.tan(math.radians(params["delta_max_deg"]))
    )
    assert plan["r_min_second"] >= required_radius * 1.05 - 1e-4
    assert search["fallback_collision_free"] >= 1
    assert search["direct_candidates_tested"] == 9


def test_negative_goal_x_places_correction_point_ahead_then_changes_to_reverse():
    params = base_params()
    params["goal_x"] = -0.75
    params["goal_y"] = 0.6
    params["max_steering_rate_deg_s"] = 100.0

    from obstacle_aware_planner import build_plan as real_build_plan

    def reject_direct_candidates(candidate_params, enforce_vehicle_limits=True):
        is_direct = (
            math.isclose(float(candidate_params["xf"]), params["goal_x"])
            and math.isclose(float(candidate_params["yf"]), params["goal_y"])
        )
        if is_direct:
            raise ValueError("forced direct-candidate rejection for test")
        return real_build_plan(
            candidate_params,
            enforce_vehicle_limits=enforce_vehicle_limits,
        )

    with patch(
        "obstacle_aware_planner.build_plan",
        side_effect=reject_direct_candidates,
    ):
        plan, path_x, path_y, path_yaw, search = build_correction_point_plan(
            params,
            None,
            (0.0, 0.0, 0.0),
            approach_search_max_m=3.0,
            approach_search_step_m=0.1,
        )

    assert plan["planning_mode"] == "straight_approach"
    assert plan["first_segment_direction"] == "forward"
    assert plan["maneuver_count"] == 2
    assert plan["gear_change_s"] is not None

    correction = plan["correction_point"]
    assert correction["side"] == "ahead"
    assert correction["world_x"] > 0.0
    assert math.isclose(correction["world_y"], 0.0, abs_tol=1e-9)

    correction_index = int(
        np.argmin(
            np.hypot(
                path_x - correction["world_x"],
                path_y - correction["world_y"],
            )
        )
    )
    assert correction_index > 0
    assert np.all(np.diff(path_x[:correction_index + 1]) >= -1e-9)
    assert np.allclose(path_y[:correction_index + 1], 0.0, atol=1e-8)
    assert np.allclose(path_yaw[:correction_index + 1], 0.0, atol=1e-8)

    assert np.any(np.asarray(plan["v"][:correction_index]) > 0.0)
    assert math.isclose(
        float(plan["v"][correction_index]), 0.0, abs_tol=1e-12
    )
    assert np.any(np.asarray(plan["v"][correction_index + 1:]) < 0.0)

    required_radius = (
        params["wheelbase"] / math.tan(math.radians(params["delta_max_deg"]))
    )
    assert plan["r_min_second"] >= required_radius * 1.05 - 1e-4
    assert search["selected_correction_side"] == "ahead"


def test_body_yaw_reference_is_continuous_at_forward_to_reverse_cusp_near_pi():
    params = base_params()
    params["goal_x"] = -0.65
    params["goal_y"] = 0.6
    params["max_steering_rate_deg_s"] = 100.0

    from obstacle_aware_planner import build_plan as real_build_plan

    def reject_direct_candidates(candidate_params, enforce_vehicle_limits=True):
        is_direct = (
            math.isclose(float(candidate_params["xf"]), params["goal_x"])
            and math.isclose(float(candidate_params["yf"]), params["goal_y"])
        )
        if is_direct:
            raise ValueError("forced direct-candidate rejection for test")
        return real_build_plan(
            candidate_params,
            enforce_vehicle_limits=enforce_vehicle_limits,
        )

    start = (2.0, 0.0, -math.pi)
    with patch(
        "obstacle_aware_planner.build_plan",
        side_effect=reject_direct_candidates,
    ):
        plan, path_x, path_y, path_yaw, _ = build_correction_point_plan(
            params,
            None,
            start,
            approach_search_max_m=3.0,
            approach_search_step_m=0.1,
        )

    correction = plan["correction_point"]
    correction_index = int(
        np.argmin(
            np.hypot(
                path_x - correction["world_x"],
                path_y - correction["world_y"],
            )
        )
    )
    assert correction_index > 0
    assert correction["side"] == "ahead"
    assert plan["first_segment_direction"] == "forward"
    assert math.isclose(
        float(path_yaw[correction_index]),
        -math.pi,
        abs_tol=1e-8,
    )

    # The reverse template's +pi and odometry's -pi are equivalent angles.
    # Their stored/interpolated representations must nevertheless be
    # continuous at the concatenation point.
    yaw_steps = np.abs(np.diff(np.asarray(path_yaw, dtype=float)))
    assert float(np.max(yaw_steps)) < math.radians(5.0)
    assert float(np.max(yaw_steps)) < math.pi


def test_direct_clothoid_reaches_both_lateral_sides_when_feasible():
    for lateral_goal in (0.5, -0.5):
        params = base_params()
        params["goal_y"] = lateral_goal
        plan, path_x, path_y, _, _ = build_correction_point_plan(
            params, None, (0.0, 0.0, 0.0)
        )
        assert plan["planning_mode"] == "direct"
        assert math.isclose(
            float(path_x[-1]), -params["goal_x"], abs_tol=1e-4
        )
        assert math.isclose(
            float(path_y[-1]), -lateral_goal, abs_tol=1e-4
        )
        assert plan["endpoint_error"] < 1e-4
        assert np.all(np.isfinite(path_x))
        assert np.all(np.isfinite(path_y))


def test_all_rejected_candidates_are_returned_for_rviz_diagnostics():
    params = base_params()
    params.update(
        {
            "goal_x": 1.75,
            "goal_y": -0.2,
            "max_steering_rate_deg_s": 1e-6,
        }
    )
    empty_obstacles = {"frame_id": "odom", "rectangles": []}

    try:
        build_correction_point_plan(
            params,
            empty_obstacles,
            (0.0, 0.0, math.pi),
            arc_ratio_min=1.00,
            arc_ratio_max=3.00,
            arc_ratio_step=0.25,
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


def test_correction_point_distance_is_solved_from_steering_limit():
    params = base_params()
    minimum_radius = (
        params["wheelbase"] / math.tan(math.radians(params["delta_max_deg"]))
    )
    distance = _minimum_straight_approach_distance(
        params,
        goal_x=10.75,
        goal_y=-0.5,
        arc_ratio=1.0,
        minimum_radius=minimum_radius,
        max_distance=2.0,
        step=0.1,
        radius_margin=1.05,
    )
    geometry = calculate_double_clothoid_params(
        (0.0, 0.0),
        (10.75 - distance, -0.5),
        0.0,
        1.0,
    )
    assert distance >= 0.1
    assert geometry["Rmin"] >= minimum_radius * 1.05 - 1e-6


def test_correction_point_search_rejects_goal_too_close_to_place_point_behind_robot():
    params = base_params()
    minimum_radius = (
        params["wheelbase"] / math.tan(math.radians(params["delta_max_deg"]))
    )
    try:
        _minimum_straight_approach_distance(
            params,
            goal_x=0.05,
            goal_y=0.10,
            arc_ratio=1.0,
            minimum_radius=minimum_radius,
            max_distance=1.0,
            step=0.10,
            radius_margin=1.05,
        )
    except ValueError as exc:
        assert "too close" in str(exc) or "goal_x must be positive" in str(exc)
    else:
        raise AssertionError(
            "A correction point behind the robot must remain before the goal"
        )


def test_initial_yaw_rotates_path_and_rear_correction_axis():
    params = base_params()
    params["goal_x"] = 10.75
    params["goal_y"] = -0.5
    params["max_steering_rate_deg_s"] = 100.0
    start = (2.0, -1.0, math.pi / 2.0)

    from obstacle_aware_planner import build_plan as real_build_plan

    def reject_direct_candidates(candidate_params, enforce_vehicle_limits=True):
        is_direct = (
            math.isclose(float(candidate_params["xf"]), params["goal_x"])
            and math.isclose(float(candidate_params["yf"]), params["goal_y"])
        )
        if is_direct:
            raise ValueError("forced direct-candidate rejection for test")
        return real_build_plan(
            candidate_params,
            enforce_vehicle_limits=enforce_vehicle_limits,
        )

    with patch(
        "obstacle_aware_planner.build_plan",
        side_effect=reject_direct_candidates,
    ):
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
    correction = plan["correction_point"]
    offset_x = correction["world_x"] - start[0]
    offset_y = correction["world_y"] - start[1]
    cross_track_to_start_axis = (
        -math.sin(start[2]) * offset_x
        + math.cos(start[2]) * offset_y
    )
    along_body_forward = (
        math.cos(start[2]) * offset_x + math.sin(start[2]) * offset_y
    )
    assert abs(cross_track_to_start_axis) < 1e-8
    assert along_body_forward < 0.0
    assert math.isclose(float(path_x[0]), start[0], abs_tol=1e-8)
    assert math.isclose(float(path_y[0]), start[1], abs_tol=1e-8)
    assert math.isclose(float(path_x[-1]), expected_goal_x, abs_tol=1e-4)
    assert math.isclose(float(path_y[-1]), expected_goal_y, abs_tol=1e-4)
    assert math.isclose(float(path_yaw[0]), start[2], abs_tol=1e-8)
    assert np.all(np.asarray(plan["v"]) < 0.0)
