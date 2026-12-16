#!/usr/bin/env python3
"""Obstacle-aware reverse double-clothoid selection and 2-D footprint checks."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from clothoid_planner import (
    build_plan,
    calculate_double_clothoid_params,
    transform_plan_to_pose,
)


class CorrectionPointPlanningError(ValueError):
    """No executable candidate exists; carries paths for RViz diagnostics."""

    def __init__(
        self,
        message: str,
        diagnostic_paths: list[dict[str, Any]],
        geometry_rejections: list[dict[str, Any]],
        correction_point_world: tuple[float, float],
        goal_world: tuple[float, float],
    ) -> None:
        super().__init__(message)
        self.diagnostic_paths = diagnostic_paths
        self.geometry_rejections = geometry_rejections
        self.correction_point_world = correction_point_world
        self.goal_world = goal_world


def load_obstacles(path: str) -> dict[str, Any]:
    """Load one wall-with-recess description and convert it to world rectangles."""
    file_path = Path(path).expanduser()
    if not file_path.is_file():
        raise ValueError(f"Obstacle file does not exist: {file_path}")

    try:
        data = yaml.safe_load(file_path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"Cannot read obstacle file {file_path}: {exc}") from exc

    if not isinstance(data, dict) or not isinstance(data.get("wall"), dict):
        raise ValueError("Obstacle YAML must contain a 'wall' mapping")

    wall = data["wall"]
    opening = wall.get("opening_start")
    if not isinstance(opening, dict):
        raise ValueError("wall.opening_start must contain x and y")

    try:
        x0 = float(opening["x"])
        y0 = float(opening["y"])
        yaw = float(wall["yaw_rad"])
        width = float(wall["opening_width_m"])
        depth = float(wall["recess_depth_m"])
        thickness = float(wall.get("thickness_m", 0.05))
        before = float(wall.get("length_before_m", 1.5))
        after = float(wall.get("length_after_m", 1.5))
        inward_sign = int(wall.get("inward_sign", 1))
        height = float(wall.get("height_m", 0.25))
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"Invalid wall geometry in {file_path}: {exc}") from exc

    values = (x0, y0, yaw, width, depth, thickness, before, after, height)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Obstacle geometry values must be finite")
    if width <= 0.0 or depth <= 0.0 or thickness <= 0.0:
        raise ValueError("Opening width, recess depth and wall thickness must be positive")
    if before <= 0.0 or after <= 0.0 or height <= 0.0:
        raise ValueError("Wall side lengths and height must be positive")
    if inward_sign not in (-1, 1):
        raise ValueError("wall.inward_sign must be either -1 or +1")
    if 2.0 * thickness >= width:
        raise ValueError("Wall thickness leaves no usable opening width")

    tangent = np.array([math.cos(yaw), math.sin(yaw)], dtype=float)
    normal = inward_sign * np.array([-math.sin(yaw), math.cos(yaw)], dtype=float)
    origin = np.array([x0, y0], dtype=float)
    rectangles = []

    def add_rectangle(name: str, s0: float, s1: float, n0: float, n1: float):
        if s1 <= s0 or n1 <= n0:
            raise ValueError(f"Invalid obstacle rectangle: {name}")
        local = np.array(
            [[s0, n0], [s1, n0], [s1, n1], [s0, n1]], dtype=float
        )
        polygon = origin + local[:, 0:1] * tangent + local[:, 1:2] * normal
        center_local = np.array([(s0 + s1) / 2.0, (n0 + n1) / 2.0])
        center = origin + center_local[0] * tangent + center_local[1] * normal
        rectangles.append(
            {
                "name": name,
                "polygon": polygon,
                "center_x": float(center[0]),
                "center_y": float(center[1]),
                "yaw": yaw,
                "length": float(s1 - s0),
                "width": float(n1 - n0),
                "height": height,
            }
        )

    # The wall face is on the side opposite the recess interior.
    add_rectangle("wall_left", -before, 0.0, -thickness, 0.0)
    add_rectangle("wall_right", width, width + after, -thickness, 0.0)

    # Recess side returns and its back wall.
    add_rectangle("recess_left_return", 0.0, thickness, 0.0, depth)
    add_rectangle("recess_right_return", width - thickness, width, 0.0, depth)
    add_rectangle("recess_back", 0.0, width, depth, depth + thickness)

    return {
        "name": str(data.get("name", file_path.stem)),
        "frame_id": str(data.get("frame_id", "odom")),
        "source": str(file_path),
        "wall": {
            "opening_start": (x0, y0),
            "yaw_rad": yaw,
            "opening_width_m": width,
            "recess_depth_m": depth,
            "thickness_m": thickness,
            "inward_sign": inward_sign,
        },
        "rectangles": rectangles,
    }


def _car_polygon(
    x: float,
    y: float,
    yaw: float,
    length: float,
    width: float,
    rear_offset: float,
    clearance: float,
) -> np.ndarray:
    """Return the rotated vehicle footprint around the rear-axle reference point."""
    x_min = -rear_offset - clearance
    x_max = length - rear_offset + clearance
    half_width = width / 2.0 + clearance
    local = np.array(
        [
            [x_min, -half_width],
            [x_max, -half_width],
            [x_max, half_width],
            [x_min, half_width],
        ],
        dtype=float,
    )
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    rotation = np.array([[cosine, -sine], [sine, cosine]])
    return local @ rotation.T + np.array([x, y], dtype=float)


def _polygons_intersect(first: np.ndarray, second: np.ndarray) -> bool:
    """Separating-axis test for two convex polygons; touching counts as collision."""
    for polygon in (first, second):
        edges = np.roll(polygon, -1, axis=0) - polygon
        for edge in edges:
            axis = np.array([-edge[1], edge[0]], dtype=float)
            norm = float(np.linalg.norm(axis))
            if norm <= 1e-12:
                continue
            axis /= norm
            first_projection = first @ axis
            second_projection = second @ axis
            if (
                float(np.max(first_projection))
                < float(np.min(second_projection)) - 1e-10
                or float(np.max(second_projection))
                < float(np.min(first_projection)) - 1e-10
            ):
                return False
    return True


def _first_collision(
    x_path: np.ndarray,
    y_path: np.ndarray,
    yaw_path: np.ndarray,
    rectangles: list[dict[str, Any]],
    length: float,
    width: float,
    rear_offset: float,
    clearance: float,
    sample_step: float,
) -> dict[str, Any] | None:
    """Check the complete rectangle along a densely sampled path."""
    if len(x_path) < 2:
        raise ValueError("Trajectory must contain at least two samples")

    obstacle_polygons = [np.asarray(item["polygon"], dtype=float) for item in rectangles]
    for index in range(len(x_path) - 1):
        x0 = float(x_path[index])
        y0 = float(y_path[index])
        yaw0 = float(yaw_path[index])
        x1 = float(x_path[index + 1])
        y1 = float(y_path[index + 1])
        yaw1 = float(yaw_path[index + 1])
        distance = math.hypot(x1 - x0, y1 - y0)
        subdivisions = max(1, int(math.ceil(distance / sample_step)))
        for substep in range(subdivisions + 1):
            fraction = substep / subdivisions
            x = x0 + fraction * (x1 - x0)
            y = y0 + fraction * (y1 - y0)
            yaw = yaw0 + fraction * (yaw1 - yaw0)
            footprint = _car_polygon(
                x, y, yaw, length, width, rear_offset, clearance
            )
            for obstacle, polygon in zip(rectangles, obstacle_polygons):
                if _polygons_intersect(footprint, polygon):
                    return {
                        "path_sample": index,
                        "obstacle": obstacle["name"],
                        "x": x,
                        "y": y,
                    }

    footprint = _car_polygon(
        float(x_path[-1]),
        float(y_path[-1]),
        float(yaw_path[-1]),
        length,
        width,
        rear_offset,
        clearance,
    )
    for obstacle, polygon in zip(rectangles, obstacle_polygons):
        if _polygons_intersect(footprint, polygon):
            return {
                "path_sample": len(x_path) - 1,
                "obstacle": obstacle["name"],
                "x": float(x_path[-1]),
                "y": float(y_path[-1]),
            }
    return None


def search_collision_free_plan(
    params: dict[str, Any],
    obstacle_map: dict[str, Any] | None,
    start_pose: tuple[float, float, float],
    arc_ratio_min: float = 0.10,
    arc_ratio_max: float = 3.00,
    arc_ratio_step: float = 0.05,
    vehicle_length: float = 0.29,
    vehicle_width: float = 0.22,
    rear_offset: float = 0.035,
    clearance: float = 0.005,
    sample_step: float = 0.01,
):
    """Search arc ratios and return the shortest collision-free endpoint plan."""
    values = (
        arc_ratio_min,
        arc_ratio_max,
        arc_ratio_step,
        vehicle_length,
        vehicle_width,
        rear_offset,
        clearance,
        sample_step,
    )
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("Arc-ratio search and vehicle geometry values must be finite")
    if arc_ratio_min <= 0.0 or arc_ratio_max < arc_ratio_min or arc_ratio_step <= 0.0:
        raise ValueError("Invalid arc-ratio search range")
    if vehicle_length <= 0.0 or vehicle_width <= 0.0:
        raise ValueError("Vehicle dimensions must be positive")
    if not 0.0 <= rear_offset < vehicle_length:
        raise ValueError("rear axle offset must be in [0, vehicle_length)")
    if clearance < 0.0 or sample_step <= 0.0:
        raise ValueError("Collision clearance must be nonnegative and sample step positive")

    if obstacle_map is None:
        ratios = [float(params["arcRatio"])]
        rectangles = []
    else:
        rectangles = obstacle_map["rectangles"]
        count = int(round((arc_ratio_max - arc_ratio_min) / arc_ratio_step))
        ratios = [
            round(arc_ratio_min + index * arc_ratio_step, 8)
            for index in range(count + 1)
        ]
        if not math.isclose(ratios[-1], arc_ratio_max, abs_tol=1e-8):
            raise ValueError("Arc-ratio range must be divisible by the search step")

    feasible = []
    rejected_geometry = 0
    rejected_collision = 0
    first_collision = None

    for ratio in ratios:
        candidate_params = dict(params)
        candidate_params["arcRatio"] = ratio
        try:
            plan = build_plan(candidate_params)
            path_x, path_y, path_yaw = transform_plan_to_pose(plan, start_pose)
        except (ValueError, FloatingPointError, OverflowError):
            rejected_geometry += 1
            continue

        collision = (
            _first_collision(
                np.asarray(path_x, dtype=float),
                np.asarray(path_y, dtype=float),
                np.asarray(path_yaw, dtype=float),
                rectangles,
                vehicle_length,
                vehicle_width,
                rear_offset,
                clearance,
                sample_step,
            )
            if rectangles
            else None
        )

        if collision is not None:
            rejected_collision += 1
            if first_collision is None:
                first_collision = collision
            continue

        feasible.append(
            (
                float(plan["length"]),
                ratio,
                plan,
                path_x,
                path_y,
                path_yaw,
            )
        )

    if not feasible:
        detail = ""
        if first_collision:
            detail = (
                f"; first detected collision with '{first_collision['obstacle']}' "
                f"near ({first_collision['x']:.3f}, {first_collision['y']:.3f}) m"
            )
        raise ValueError(
            f"No collision-free trajectory found: tested {len(ratios)} arcRatio "
            f"values, {rejected_geometry} geometrically invalid and "
            f"{rejected_collision} colliding{detail}"
        )

    feasible.sort(key=lambda item: (item[0], item[1]))
    length, ratio, plan, path_x, path_y, path_yaw = feasible[0]
    plan["arcRatio"] = float(ratio)
    plan["collision_search"] = {
        "candidates_tested": len(ratios),
        "geometrically_invalid": rejected_geometry,
        "colliding": rejected_collision,
        "collision_free": len(feasible),
        "selected_arc_ratio": float(ratio),
        "selected_length_m": float(length),
    }
    return plan, path_x, path_y, path_yaw, plan["collision_search"]


def _fixed_goal_relative_approach_offset(
    params: dict[str, Any],
    lateral_offset: float,
    anchor_arc_ratio: float = 1.0,
    radius_margin: float = 1.10,
) -> tuple[float, float]:
    """Return a fixed approach-to-goal offset in the reverse-travel frame.

    The lateral offset is fixed by the vehicle width. The longitudinal offset
    is solved from the minimum turning radius, so the final clothoid is sized
    from the goal and vehicle geometry only; it does not depend on the start
    pose. A zero lateral offset is the straight-entry special case.
    """
    wheelbase = float(params["wheelbase"])
    delta_max = math.radians(float(params["delta_max_deg"]))
    if wheelbase <= 0.0 or not 0.0 < delta_max < math.pi / 2.0:
        raise ValueError("Invalid wheelbase or maximum steering angle")
    if anchor_arc_ratio <= 0.0 or radius_margin < 1.0:
        raise ValueError("Invalid fixed approach geometry settings")

    minimum_radius = wheelbase / math.tan(delta_max)
    target_radius = minimum_radius * radius_margin
    lateral = float(lateral_offset)

    if abs(lateral) <= 1e-9:
        return max(1.0, target_radius * 1.25), 0.0

    def radius_for(longitudinal: float) -> float:
        geometry = calculate_double_clothoid_params(
            (0.0, 0.0),
            (float(longitudinal), lateral),
            0.0,
            float(anchor_arc_ratio),
        )
        return float(geometry["Rmin"])

    low = abs(lateral) * (1.0 + 1e-5)
    high = max(1.0, 2.0 * target_radius, 2.0 * abs(lateral))
    radius_high = radius_for(high)
    while radius_high < target_radius and high < 100.0:
        high *= 2.0
        radius_high = radius_for(high)
    if radius_high < target_radius:
        raise ValueError(
            "Could not size the fixed approach-to-goal clothoid to the "
            "vehicle minimum turning radius"
        )

    # Find the shortest longitudinal offset whose radius has a 10% margin.
    for _ in range(48):
        middle = 0.5 * (low + high)
        if radius_for(middle) < target_radius:
            low = middle
        else:
            high = middle
    return float(high), lateral


def build_correction_point_plan(
    params: dict[str, Any],
    obstacle_map: dict[str, Any] | None,
    start_pose: tuple[float, float, float],
    arc_ratio_min: float = 0.10,
    arc_ratio_max: float = 3.00,
    arc_ratio_step: float = 0.05,
    vehicle_length: float = 0.29,
    vehicle_width: float = 0.22,
    rear_offset: float = 0.035,
    clearance: float = 0.005,
    sample_step: float = 0.01,
):
    """Plan in two ordered stages around a goal-relative fixed approach point.

    Stage 1 fixes the approach point relative to the final pose. Its lateral
    offset equals vehicle width plus clearance (on the side selected by goal_y);
    its longitudinal offset is sized using the minimum steering radius.

    Stage 2 plans the robot path from the measured start pose to that fixed
    approach point. Both stages use the project's double-clothoid generator,
    share the same tangent at the junction, and are checked as one vehicle path.
    Failed candidate curves are returned for RViz diagnostics only.
    """
    values = (
        arc_ratio_min, arc_ratio_max, arc_ratio_step,
        vehicle_length, vehicle_width, rear_offset, clearance, sample_step,
    )
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("Arc-ratio search and vehicle geometry values must be finite")
    if arc_ratio_min <= 0.0 or arc_ratio_max < arc_ratio_min or arc_ratio_step <= 0.0:
        raise ValueError("Invalid arc-ratio search range")
    if vehicle_length <= 0.0 or vehicle_width <= 0.0:
        raise ValueError("Vehicle dimensions must be positive")
    if not 0.0 <= rear_offset < vehicle_length:
        raise ValueError("rear axle offset must be in [0, vehicle_length)")
    if clearance < 0.0 or sample_step <= 0.0:
        raise ValueError("Collision clearance must be nonnegative and sample step positive")
    if obstacle_map is not None and obstacle_map.get("frame_id") is None:
        raise ValueError("Obstacle map has no frame_id")

    goal_x = float(params.get("goal_x", params.get("xf", 2.5)))
    goal_y = float(params.get("goal_y", params.get("yf", 2.0)))
    ds = float(params["ds"])
    speed = float(params["constant_speed_mps"])
    if not all(math.isfinite(value) for value in (goal_x, goal_y, ds, speed)):
        raise ValueError("Goal coordinates and motion parameters must be finite")
    if ds <= 0.0 or speed <= 0.0:
        raise ValueError("ds and constant_speed_mps must be positive")

    px, py, yaw = (float(value) for value in start_pose)
    if not all(math.isfinite(value) for value in (px, py, yaw)):
        raise ValueError("Start odometry pose must be finite")

    # Express the requested endpoint in the world frame. This transform is
    # independent of whether the direct or fixed-approach mode is selected.
    reverse_yaw = yaw + math.pi
    cosine = math.cos(reverse_yaw)
    sine = math.sin(reverse_yaw)

    def reverse_vector_to_world(
        vx: float,
        vy: float,
    ) -> tuple[float, float]:
        return (
            px + cosine * vx - sine * vy,
            py + sine * vx + cosine * vy,
        )

    goal_world = reverse_vector_to_world(goal_x, goal_y)

    # Arc-ratio optimisation is geometric and must not depend on whether
    # obstacle checking is enabled. Always test the complete configured range
    # for both the direct one-manoeuvre attempt and the fixed-approach fallback.
    count = int(round((arc_ratio_max - arc_ratio_min) / arc_ratio_step))
    ratios = [
        round(arc_ratio_min + index * arc_ratio_step, 8)
        for index in range(count + 1)
    ]
    if not math.isclose(ratios[-1], arc_ratio_max, abs_tol=1e-8):
        raise ValueError("Arc-ratio range must be divisible by the search step")
    rectangles = obstacle_map["rectangles"] if obstacle_map is not None else []

    # Stage 0: first try to park directly by reversing from the current pose
    # to the requested endpoint. If any candidate respects the complete
    # vehicle and obstacle constraints, prefer it over the approach-point
    # fallback. This is the one-manoeuvre solution.
    direct_feasible = []
    direct_diagnostic_paths = []
    direct_geometry_rejections = []
    direct_rejected_collision = 0
    direct_rejected_steering = 0
    direct_rejected_rate = 0
    direct_first_collision = None

    delta_limit_deg = float(params["delta_max_deg"])
    rate_limit_deg_s = float(params.get("max_steering_rate_deg_s", 45.0))
    min_allowed_radius = float(params["wheelbase"]) / math.tan(
        math.radians(delta_limit_deg)
    )

    for ratio in ratios:
        direct_params = dict(params)
        direct_params.update(
            {
                "x0": 0.0,
                "y0": 0.0,
                "xf": goal_x,
                "yf": goal_y,
                "theta0": 0.0,
                "arcRatio": ratio,
            }
        )
        try:
            direct_plan = build_plan(
                direct_params,
                enforce_vehicle_limits=False,
            )
            direct_x, direct_y, direct_yaw = transform_plan_to_pose(
                direct_plan, (px, py, yaw)
            )
        except (ValueError, FloatingPointError, OverflowError) as exc:
            direct_geometry_rejections.append(
                {"arc_ratio": float(ratio), "reason": str(exc)}
            )
            continue

        direct_radius = float(direct_plan["Rmin"])
        direct_max_delta = float(direct_plan["max_delta_deg"])
        direct_rate = math.degrees(
            float(np.max(np.abs(np.asarray(direct_plan["delta_ds"]))))
            * speed
        )
        radius_violation = (
            math.isfinite(direct_radius)
            and direct_radius + 1e-9 < min_allowed_radius
        )
        angle_violation = direct_max_delta > delta_limit_deg + 1e-7
        rate_violation = direct_rate > rate_limit_deg_s + 1e-7
        steering_violation = radius_violation or angle_violation

        collision = (
            _first_collision(
                np.asarray(direct_x, dtype=float),
                np.asarray(direct_y, dtype=float),
                np.asarray(direct_yaw, dtype=float),
                rectangles,
                vehicle_length,
                vehicle_width,
                rear_offset,
                clearance,
                sample_step,
            )
            if rectangles
            else None
        )

        if collision is not None:
            direct_rejected_collision += 1
            if direct_first_collision is None:
                direct_first_collision = collision
        if steering_violation:
            direct_rejected_steering += 1
        if rate_violation:
            direct_rejected_rate += 1

        if collision is not None or steering_violation or rate_violation:
            has_steering_error = steering_violation or rate_violation
            if collision is not None and has_steering_error:
                reason_code = "steering_and_collision"
                reason = "direct path violates steering/rate limits and collides"
            elif collision is not None:
                reason_code = "collision"
                reason = (
                    f"direct path collision with {collision['obstacle']} near "
                    f"({collision['x']:.2f}, {collision['y']:.2f}) m"
                )
            else:
                reason_code = "steering_limit"
                reason = (
                    f"direct path Rmin={direct_radius:.3f} m "
                    f"(required >= {min_allowed_radius:.3f} m), "
                    f"peak steering={direct_max_delta:.2f} deg "
                    f"(limit {delta_limit_deg:.2f} deg), "
                    f"steering rate={direct_rate:.2f} deg/s "
                    f"(limit {rate_limit_deg_s:.2f} deg/s)"
                )
            direct_diagnostic_paths.append(
                {
                    "arc_ratio": float(ratio),
                    "mode": "direct",
                    "x": np.asarray(direct_x, dtype=float).copy(),
                    "y": np.asarray(direct_y, dtype=float).copy(),
                    "reason_code": reason_code,
                    "reason": reason,
                    "r_min": direct_radius,
                    "r_min_allowed": min_allowed_radius,
                    "max_delta_deg": direct_max_delta,
                    "delta_limit_deg": delta_limit_deg,
                    "max_steering_rate_deg_s": direct_rate,
                    "steering_rate_limit_deg_s": rate_limit_deg_s,
                    "collision": collision,
                }
            )
            continue

        direct_feasible.append(
            (
                float(direct_plan["length"]),
                float(ratio),
                direct_plan,
                direct_x,
                direct_y,
                direct_yaw,
            )
        )

    if direct_feasible:
        direct_feasible.sort(key=lambda item: (item[0], item[1]))
        direct_length, direct_ratio, direct_plan, direct_x, direct_y, direct_yaw = (
            direct_feasible[0]
        )
        direct_plan.update(
            {
                "planning_mode": "direct",
                "maneuver_count": 1,
                "first_segment_direction": "reverse",
                "gear_change_s": None,
                "approach_length": 0.0,
                "correction_to_goal_length": direct_length,
                "correction_point": None,
                "goal_world": {
                    "x": float(goal_world[0]),
                    "y": float(goal_world[1]),
                },
                "arcRatio": float(direct_ratio),
            }
        )
        direct_search = {
            "planning_mode": "direct",
            "candidates_tested": len(ratios),
            "geometrically_invalid": len(direct_geometry_rejections),
            "steering_limit_failures": direct_rejected_steering,
            "steering_rate_failures": direct_rejected_rate,
            "colliding": direct_rejected_collision,
            "collision_free": len(direct_feasible),
            "selected_arc_ratio": float(direct_ratio),
            "selected_length_m": float(direct_length),
        }
        direct_plan["collision_search"] = direct_search
        return direct_plan, direct_x, direct_y, direct_yaw, direct_search

    # No feasible direct reverse trajectory exists. Only now calculate
    # the fixed approach point relative to the final goal and prepare fallback.
    # Its offset does not depend on the start pose.
    lateral_magnitude = vehicle_width + clearance
    if abs(goal_y) <= 1e-6:
        approach_lateral = 0.0
    else:
        approach_lateral = math.copysign(lateral_magnitude, goal_y)

    approach_dx, approach_dy = _fixed_goal_relative_approach_offset(
        params,
        lateral_offset=approach_lateral,
        anchor_arc_ratio=float(params.get("approach_arc_ratio", 1.0)),
        radius_margin=1.10,
    )
    correction_local_x = goal_x - approach_dx
    correction_local_y = goal_y - approach_dy
    correction_world = reverse_vector_to_world(
        correction_local_x,
        correction_local_y,
    )
    if math.hypot(correction_local_x, correction_local_y) <= 1e-6:
        raise ValueError(
            "The fixed approach point coincides with the start pose; "
            "increase the endpoint distance"
        )

    # If the fixed approach point lies behind the car, first drive forward.
    # Otherwise, approach it by reversing. The path tangent at the junction
    # remains equal to the reverse-travel direction in either case.
    forward_first = correction_local_x < -1e-6
    if abs(correction_local_x) <= 1e-6:
        raise ValueError(
            "The fixed approach point is exactly lateral to the start; "
            "no forward/reverse path tangent can reach it"
        )
    first_direction = "forward" if forward_first else "reverse"

    feasible = []
    rejected_geometry = 0
    rejected_collision = 0
    rejected_steering = 0
    rejected_rate = 0
    first_collision = None
    first_geometry_error = None
    geometry_rejections = []
    diagnostic_paths = []

    for ratio in ratios:
        # Segment A: start -> fixed approach point.
        if forward_first:
            first_end_x = -correction_local_x
            first_end_y = -correction_local_y
        else:
            first_end_x = correction_local_x
            first_end_y = correction_local_y

        first_params = dict(params)
        first_params.update(
            {
                "x0": 0.0,
                "y0": 0.0,
                "xf": first_end_x,
                "yf": first_end_y,
                "theta0": 0.0,
                "arcRatio": ratio,
            }
        )

        # Segment B: fixed approach point -> final point. The offset of this
        # segment was fixed before examining the start-to-approach geometry.
        second_params = dict(params)
        second_params.update(
            {
                "x0": 0.0,
                "y0": 0.0,
                "xf": approach_dx,
                "yf": approach_dy,
                "theta0": 0.0,
                "arcRatio": ratio,
            }
        )

        try:
            first_plan = build_plan(
                first_params,
                enforce_vehicle_limits=False,
            )
            second_plan = build_plan(
                second_params,
                enforce_vehicle_limits=False,
            )
        except (ValueError, FloatingPointError, OverflowError) as exc:
            rejected_geometry += 1
            geometry_rejections.append(
                {"arc_ratio": float(ratio), "reason": str(exc)}
            )
            if first_geometry_error is None:
                first_geometry_error = str(exc)
            continue

        # Transform Segment A. The existing generator represents reverse
        # vehicle yaw as path tangent + pi. For a forward approach, remove
        # that pi and invert the physical steering sign.
        if forward_first:
            c_yaw = math.cos(yaw)
            s_yaw = math.sin(yaw)
            first_x_world = (
                px
                + c_yaw * np.asarray(first_plan["x"])
                - s_yaw * np.asarray(first_plan["y"])
            )
            first_y_world = (
                py
                + s_yaw * np.asarray(first_plan["x"])
                + c_yaw * np.asarray(first_plan["y"])
            )
            first_yaw_world = yaw + np.asarray(first_plan["theta_path"])
            first_delta = -np.asarray(first_plan["delta"], dtype=float)
            first_speed = speed
        else:
            (
                first_x_world,
                first_y_world,
                first_yaw_world,
            ) = transform_plan_to_pose(first_plan, (px, py, yaw))
            first_delta = np.asarray(first_plan["delta"], dtype=float)
            first_speed = -speed

        # Transform Segment B from the approach point. Its initial body yaw
        # equals the vehicle yaw at the end of Segment A.
        (
            second_x_world,
            second_y_world,
            second_yaw_world,
        ) = transform_plan_to_pose(
            second_plan,
            (correction_world[0], correction_world[1], yaw),
        )

        first_s = np.asarray(first_plan["s"], dtype=float)
        second_s = np.asarray(second_plan["s"], dtype=float)
        first_length = float(first_s[-1])
        path_x = np.concatenate(
            (np.asarray(first_x_world), np.asarray(second_x_world)[1:])
        )
        path_y = np.concatenate(
            (np.asarray(first_y_world), np.asarray(second_y_world)[1:])
        )
        path_yaw = np.concatenate(
            (np.asarray(first_yaw_world), np.asarray(second_yaw_world)[1:])
        )
        path_s = np.concatenate((first_s, first_length + second_s[1:]))

        first_kappa = np.asarray(first_plan["kappa"], dtype=float)
        second_kappa = np.asarray(second_plan["kappa"], dtype=float)
        kappa = np.concatenate((first_kappa, second_kappa[1:]))
        delta = np.concatenate(
            (first_delta, np.asarray(second_plan["delta"], dtype=float)[1:])
        )
        speed_profile = np.concatenate(
            (
                np.full(len(first_s), first_speed, dtype=float),
                np.full(len(second_s) - 1, -speed, dtype=float),
            )
        )
        if forward_first:
            # Stop at the fixed approach point before selecting reverse gear.
            speed_profile[len(first_s) - 1] = 0.0

        # Check both mechanical steering magnitude and steering-rate limits
        # for both segments, using the actual commanded speed magnitude.
        minimum_radius = float(first_plan["Rmin_allowed"])
        first_radius = float(first_plan["Rmin"])
        second_radius = float(second_plan["Rmin"])
        radius_violation = any(
            math.isfinite(radius) and radius + 1e-9 < minimum_radius
            for radius in (first_radius, second_radius)
        )
        delta_limit_deg = float(params["delta_max_deg"])
        max_delta_deg = max(
            float(first_plan["max_delta_deg"]),
            float(second_plan["max_delta_deg"]),
        )
        angle_violation = max_delta_deg > delta_limit_deg + 1e-7

        first_rate = (
            float(np.max(np.abs(np.asarray(first_plan["delta_ds"])))) * speed
        )
        second_rate = (
            float(np.max(np.abs(np.asarray(second_plan["delta_ds"])))) * speed
        )
        max_rate_deg_s = math.degrees(max(first_rate, second_rate))
        rate_limit_deg_s = float(params.get("max_steering_rate_deg_s", 45.0))
        rate_violation = max_rate_deg_s > rate_limit_deg_s + 1e-7
        steering_violation = radius_violation or angle_violation

        if steering_violation:
            rejected_steering += 1
        if rate_violation:
            rejected_rate += 1

        collision = (
            _first_collision(
                path_x, path_y, path_yaw, rectangles,
                vehicle_length, vehicle_width, rear_offset,
                clearance, sample_step,
            )
            if rectangles
            else None
        )
        if collision is not None:
            rejected_collision += 1
            if first_collision is None:
                first_collision = collision

        if collision is not None or steering_violation or rate_violation:
            has_steering_error = steering_violation or rate_violation
            if collision is not None and has_steering_error:
                reason_code = "steering_and_collision"
                reason = "steering/rate limit and obstacle collision"
            elif collision is not None:
                reason_code = "collision"
                reason = (
                    f"collision with {collision['obstacle']} near "
                    f"({collision['x']:.2f}, {collision['y']:.2f}) m"
                )
            else:
                reason_code = "steering_limit"
                reason = (
                    f"Rmin first/second={first_radius:.3f}/{second_radius:.3f} m "
                    f"(required >= {minimum_radius:.3f} m), "
                    f"peak steering={max_delta_deg:.2f} deg "
                    f"(limit {delta_limit_deg:.2f} deg), "
                    f"steering rate={max_rate_deg_s:.2f} deg/s "
                    f"(limit {rate_limit_deg_s:.2f} deg/s)"
                )

            diagnostic_paths.append(
                {
                    "arc_ratio": float(ratio),
                    "x": path_x.copy(),
                    "y": path_y.copy(),
                    "reason_code": reason_code,
                    "reason": reason,
                    "r_min_first": first_radius,
                    "r_min_second": second_radius,
                    "r_min_allowed": minimum_radius,
                    "max_delta_deg": max_delta_deg,
                    "delta_limit_deg": delta_limit_deg,
                    "max_steering_rate_deg_s": max_rate_deg_s,
                    "steering_rate_limit_deg_s": rate_limit_deg_s,
                    "collision": collision,
                }
            )
            continue

        combined = dict(second_plan)
        combined.update(
            {
                "planning_mode": "fixed_approach",
                "s": path_s,
                "x": path_x,
                "y": path_y,
                "theta": path_yaw,
                "theta_path": path_yaw - math.pi,
                "kappa": kappa,
                "delta": delta,
                "delta_ds": np.gradient(delta, path_s),
                "v": speed_profile,
                "length": float(path_s[-1]),
                "end_x": float(goal_x),
                "end_y": float(goal_y),
                "endpoint_error": math.hypot(
                    float(path_x[-1]) - goal_world[0],
                    float(path_y[-1]) - goal_world[1],
                ),
                "arcRatio": float(ratio),
                "correction_point": {
                    "correction_x": float(correction_local_x),
                    "correction_y": float(correction_local_y),
                    "world_x": float(correction_world[0]),
                    "world_y": float(correction_world[1]),
                    "offset_from_goal_x": float(-approach_dx),
                    "offset_from_goal_y": float(-approach_dy),
                    "approach_offset_x": float(approach_dx),
                    "approach_offset_y": float(approach_dy),
                },
                "goal_world": {
                    "x": float(goal_world[0]),
                    "y": float(goal_world[1]),
                },
                "straight_length": 0.0,
                "approach_length": first_length,
                "correction_to_goal_length": float(second_s[-1]),
                "gear_change_s": first_length if forward_first else None,
                "maneuver_count": 2 if forward_first else 1,
                "first_segment_direction": first_direction,
                "r_min_first": first_radius,
                "r_min_second": second_radius,
                "max_delta_deg": max_delta_deg,
                "max_steering_rate_deg_s": max_rate_deg_s,
                "collision_search": {},
            }
        )
        feasible.append(
            (
                float(combined["length"]),
                ratio,
                combined,
                path_x,
                path_y,
                path_yaw,
            )
        )

    if not feasible:
        detail = ""
        if first_collision:
            detail = (
                f"; first detected collision with '{first_collision['obstacle']}' "
                f"near ({first_collision['x']:.3f}, {first_collision['y']:.3f}) m"
            )
        geometry_detail = (
            f"; first geometry rejection: {first_geometry_error}"
            if first_geometry_error else ""
        )
        message = (
            f"No executable fixed-approach trajectory found: tested "
            f"{len(ratios)} arcRatio values; steering-limit failures="
            f"{rejected_steering}, steering-rate failures={rejected_rate}, "
            f"collisions={rejected_collision}, "
            f"unconstructable geometries={rejected_geometry}; "
            f"renderable failed trajectories={len(diagnostic_paths)}"
            f"{detail}{geometry_detail}"
        )
        # Preserve the failed direct-reverse candidates as well as the
        # failed fixed-approach candidates, so RViz explains why neither
        # the one-manoeuvre nor the fallback solution was accepted.
        all_diagnostic_paths = (
            direct_diagnostic_paths + diagnostic_paths
        )
        all_geometry_rejections = (
            direct_geometry_rejections + geometry_rejections
        )
        message += (
            f"; direct reverse rejected: steering={direct_rejected_steering}, "
            f"rate={direct_rejected_rate}, collisions={direct_rejected_collision}, "
            f"unconstructable={len(direct_geometry_rejections)}"
        )
        raise CorrectionPointPlanningError(
            message,
            diagnostic_paths=all_diagnostic_paths,
            geometry_rejections=all_geometry_rejections,
            correction_point_world=correction_world,
            goal_world=goal_world,
        )

    feasible.sort(key=lambda item: (item[0], item[1]))
    length, ratio, plan, path_x, path_y, path_yaw = feasible[0]
    plan["collision_search"] = {
        "candidates_tested": len(ratios),
        "geometrically_invalid": rejected_geometry,
        "steering_limit_failures": rejected_steering,
        "steering_rate_failures": rejected_rate,
        "colliding": rejected_collision,
        "collision_free": len(feasible),
        "selected_arc_ratio": float(ratio),
        "selected_length_m": float(length),
    }
    return plan, path_x, path_y, path_yaw, plan["collision_search"]

