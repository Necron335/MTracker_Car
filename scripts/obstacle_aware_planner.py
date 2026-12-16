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
    arc_ratio_min: float = 1.00,
    arc_ratio_max: float = 3.00,
    arc_ratio_step: float = 0.25,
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


def _minimum_straight_approach_distance(
    params: dict[str, Any],
    goal_x: float,
    goal_y: float,
    arc_ratio: float,
    minimum_radius: float,
    max_distance: float,
    step: float,
    radius_margin: float = 1.05,
) -> float:
    """Find the smallest collinear correction-point distance for either side.

    goal_x is measured along the reverse-travel axis:
      goal_x > 0: correction point behind the robot; straight segment reverses.
      goal_x <= 0: correction point in front of the robot; straight segment
                   moves forward, then the vehicle stops and reverses.

    The remaining clothoid endpoint is always ahead of the correction point
    in the reverse-travel coordinate system.
    """
    if max_distance <= 0.0 or step <= 0.0 or radius_margin < 1.0:
        raise ValueError("Invalid correction-point search settings")

    # Positive reverse-frame X means the target is behind the robot. Negative
    # X means the target is in front, so the staging point must be further
    # forward than the target before the final reverse clothoid.
    correction_side = 1.0 if float(goal_x) > 0.0 else -1.0

    if correction_side > 0.0:
        first_distance = step
        max_distance = min(float(max_distance), float(goal_x) - step)
    else:
        first_distance = (
            math.ceil((abs(float(goal_x)) + step - 1e-12) / step) * step
        )
        max_distance = float(max_distance)

    if max_distance < first_distance - 1e-9:
        side_name = "behind" if correction_side > 0.0 else "in front of"
        raise ValueError(
            f"The goal is too close to place a correction point {side_name} "
            "the robot while leaving room for the final clothoid"
        )

    target_radius = minimum_radius * radius_margin

    def radius_at(distance: float) -> float:
        remaining_x = float(goal_x) - correction_side * float(distance)
        geometry = calculate_double_clothoid_params(
            (0.0, 0.0),
            (remaining_x, float(goal_y)),
            0.0,
            float(arc_ratio),
        )
        return float(geometry["Rmin"])

    low = first_distance - step
    high = None
    sample_count = int(
        math.floor((max_distance - first_distance + 1e-9) / step)
    ) + 1

    # Short offsets can be outside the clothoid endpoint-angle domain. Skip
    # them and continue searching on the same side of the robot.
    for sample_index in range(sample_count):
        distance = first_distance + sample_index * step
        try:
            radius = radius_at(distance)
        except ValueError:
            low = distance
            continue
        if radius >= target_radius:
            high = distance
            break
        low = distance

    if high is None:
        raise ValueError(
            f"No correction-point distance up to {max_distance:.2f} m "
            f"produces a valid final clothoid with Rmin >= {target_radius:.3f} m"
        )

    if high <= first_distance + 1e-12:
        return float(high)

    # Refine the first valid radius crossing. The upper bound is always a
    # sampled geometry that meets the radius requirement.
    for _ in range(36):
        middle = 0.5 * (low + high)
        try:
            radius = radius_at(middle)
        except ValueError:
            radius = 0.0
        if radius >= target_radius:
            high = middle
        else:
            low = middle

    # Round up to the distance grid so the mechanical radius margin is kept.
    grid_index = math.ceil((high - 1e-12) / step)
    result = max(first_distance, grid_index * step)
    if result > max_distance + 1e-9:
        raise ValueError(
            f"Required correction-point distance exceeds {max_distance:.2f} m"
        )
    return float(result)


def build_correction_point_plan(
    params: dict[str, Any],
    obstacle_map: dict[str, Any] | None,
    start_pose: tuple[float, float, float],
    arc_ratio_min: float = 1.00,
    arc_ratio_max: float = 3.00,
    arc_ratio_step: float = 0.25,
    vehicle_length: float = 0.29,
    vehicle_width: float = 0.22,
    rear_offset: float = 0.035,
    clearance: float = 0.005,
    sample_step: float = 0.01,
    approach_search_max_m: float = 2.00,
    approach_search_step_m: float = 0.10,
    correction_radius_margin: float = 1.05,
):
    """Plan a direct reverse path first, then a straight-to-correction fallback.

    Direct mode:
      one reverse double-clothoid from the measured start pose to the goal.

    Fallback mode:
      1. Use the sign of goal_x in reverse-travel coordinates to choose the
         correction-point side: behind for positive goal_x, ahead otherwise.
      2. Drive straight to the point on the initial vehicle longitudinal axis.
      3. Reverse along a double-clothoid from that point to the goal.

    A point behind the robot gives one continuous reverse manoeuvre. A point
    ahead requires a straight forward segment, a verified stop, then reverse.

    The correction point distance is solved for each arcRatio so the final
    clothoid satisfies the vehicle's minimum turning radius. It is never
    offset laterally from the start line.
    """
    values = (
        arc_ratio_min, arc_ratio_max, arc_ratio_step,
        vehicle_length, vehicle_width, rear_offset, clearance, sample_step,
        approach_search_max_m, approach_search_step_m, correction_radius_margin,
    )
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("Planner search and vehicle geometry values must be finite")
    if arc_ratio_min <= 0.0 or arc_ratio_max < arc_ratio_min or arc_ratio_step <= 0.0:
        raise ValueError("Invalid arc-ratio search range")
    if vehicle_length <= 0.0 or vehicle_width <= 0.0:
        raise ValueError("Vehicle dimensions must be positive")
    if not 0.0 <= rear_offset < vehicle_length:
        raise ValueError("rear axle offset must be in [0, vehicle_length)")
    if clearance < 0.0 or sample_step <= 0.0:
        raise ValueError("Collision clearance must be nonnegative and sample step positive")
    if approach_search_max_m <= 0.0 or approach_search_step_m <= 0.0:
        raise ValueError("Straight-approach search distances must be positive")
    if correction_radius_margin < 1.0:
        raise ValueError("correction_radius_margin must be at least 1.0")
    if obstacle_map is not None and obstacle_map.get("frame_id") is None:
        raise ValueError("Obstacle map has no frame_id")

    goal_x = float(params.get("goal_x", params.get("xf", 2.5)))
    goal_y = float(params.get("goal_y", params.get("yf", 2.0)))
    ds = float(params["ds"])
    speed = float(params["constant_speed_mps"])
    wheelbase = float(params["wheelbase"])
    delta_limit_deg = float(params["delta_max_deg"])
    if not all(
        math.isfinite(value)
        for value in (goal_x, goal_y, ds, speed, wheelbase, delta_limit_deg)
    ):
        raise ValueError("Goal coordinates and motion parameters must be finite")
    if ds <= 0.0 or speed <= 0.0 or wheelbase <= 0.0:
        raise ValueError("ds, speed and wheelbase must be positive")
    if not 0.0 < delta_limit_deg < 45.0:
        raise ValueError("delta_max_deg must be between 0 and 45 degrees")

    px, py, yaw = (float(value) for value in start_pose)
    if not all(math.isfinite(value) for value in (px, py, yaw)):
        raise ValueError("Start odometry pose must be finite")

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

    count = int(round((arc_ratio_max - arc_ratio_min) / arc_ratio_step))
    ratios = [
        round(arc_ratio_min + index * arc_ratio_step, 8)
        for index in range(count + 1)
    ]
    if not math.isclose(ratios[-1], arc_ratio_max, abs_tol=1e-8):
        raise ValueError("Arc-ratio range must be divisible by the search step")
    rectangles = obstacle_map["rectangles"] if obstacle_map is not None else []

    minimum_radius = wheelbase / math.tan(math.radians(delta_limit_deg))
    rate_limit_deg_s = float(params.get("max_steering_rate_deg_s", 45.0))

    # First priority: direct one-manoeuvre reverse parking, sweeping every
    # configured arcRatio before considering any correction point.
    direct_feasible = []
    direct_diagnostic_paths = []
    direct_geometry_rejections = []
    direct_rejected_collision = 0
    direct_rejected_steering = 0
    direct_rejected_rate = 0
    direct_first_collision = None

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
            and direct_radius + 1e-9 < minimum_radius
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
                    f"(required >= {minimum_radius:.3f} m), "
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
                    "r_min_allowed": minimum_radius,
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
                "goal_world": {"x": float(goal_world[0]), "y": float(goal_world[1])},
                "arcRatio": float(direct_ratio),
            }
        )
        direct_search = {
            "planning_mode": "direct",
            "direct_candidates_tested": len(ratios),
            "fallback_candidates_tested": 0,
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

    # Fallback: choose the side of the correction point from the signed
    # longitudinal goal coordinate in the reverse-travel frame.
    # goal_x > 0: point behind the robot, straight reverse, then reverse clothoid.
    # goal_x <= 0: point in front, straight forward, stop, then reverse clothoid.
    correction_side = 1.0 if goal_x > 0.0 else -1.0
    fallback_max_distance = float(approach_search_max_m)
    if correction_side > 0.0:
        fallback_max_distance = min(
            fallback_max_distance,
            goal_x - approach_search_step_m,
        )
    if fallback_max_distance <= 0.0:
        raise ValueError(
            "The goal is too close to place the correction point on the "
            "selected side of the robot"
        )

    correction_point_world = None
    fallback_feasible = []
    fallback_diagnostic_paths = []
    fallback_geometry_rejections = []
    fallback_rejected_collision = 0
    fallback_rejected_steering = 0
    fallback_rejected_rate = 0
    fallback_first_collision = None
    fallback_candidates_tested = 0
    first_fallback_geometry_error = None

    for ratio in ratios:
        try:
            minimum_approach = _minimum_straight_approach_distance(
                params,
                goal_x,
                goal_y,
                float(ratio),
                minimum_radius,
                fallback_max_distance,
                approach_search_step_m,
                correction_radius_margin,
            )
        except (ValueError, FloatingPointError, OverflowError) as exc:
            fallback_geometry_rejections.append(
                {"arc_ratio": float(ratio), "reason": str(exc)}
            )
            if first_fallback_geometry_error is None:
                first_fallback_geometry_error = str(exc)
            continue

        distance_values = np.arange(
            minimum_approach,
            fallback_max_distance + 0.5 * approach_search_step_m,
            approach_search_step_m,
        )
        for approach_distance_value in distance_values:
            approach_distance = float(approach_distance_value)
            if approach_distance > fallback_max_distance + 1e-9:
                continue

            # correction_side is measured in reverse-frame X. Convert it to
            # the world/body axis: +1 is behind (reverse), -1 is ahead (forward).
            correction_world = (
                px - correction_side * approach_distance * math.cos(yaw),
                py - correction_side * approach_distance * math.sin(yaw),
            )
            if correction_point_world is None:
                correction_point_world = correction_world

            second_params = dict(params)
            second_params.update(
                {
                    "x0": 0.0,
                    "y0": 0.0,
                    "xf": goal_x - correction_side * approach_distance,
                    "yf": goal_y,
                    "theta0": 0.0,
                    "arcRatio": ratio,
                }
            )
            try:
                second_plan = build_plan(
                    second_params,
                    enforce_vehicle_limits=False,
                )
                second_x, second_y, second_yaw = transform_plan_to_pose(
                    second_plan,
                    (correction_world[0], correction_world[1], yaw),
                )
                # The odometry yaw may be represented as -pi while the
                # generated reverse template starts at +pi (or vice versa).
                # These are the same physical heading, but concatenating the
                # raw values would create a false 2*pi jump and make the
                # controller interpolate a bogus heading at the correction
                # point. Shift the entire reverse-leg angle sequence by an
                # integer number of turns so its first sample matches the
                # exact unwrapped heading used by the straight approach.
                yaw_turns = round(
                    (float(yaw) - float(second_yaw[0])) / (2.0 * math.pi)
                )
                second_yaw = (
                    np.asarray(second_yaw, dtype=float)
                    + yaw_turns * 2.0 * math.pi
                )
            except (ValueError, FloatingPointError, OverflowError) as exc:
                fallback_geometry_rejections.append(
                    {
                        "arc_ratio": float(ratio),
                        "approach_distance_m": approach_distance,
                        "reason": str(exc),
                    }
                )
                if first_fallback_geometry_error is None:
                    first_fallback_geometry_error = str(exc)
                continue

            second_radius = float(second_plan["Rmin"])
            second_max_delta = float(second_plan["max_delta_deg"])
            second_rate = math.degrees(
                float(np.max(np.abs(np.asarray(second_plan["delta_ds"]))))
                * speed
            )
            radius_violation = (
                math.isfinite(second_radius)
                and second_radius + 1e-9 < minimum_radius
            )
            angle_violation = second_max_delta > delta_limit_deg + 1e-7
            rate_violation = second_rate > rate_limit_deg_s + 1e-7
            steering_violation = radius_violation or angle_violation

            straight_count = max(
                2, int(math.ceil(approach_distance / ds))
            )
            straight_s = np.linspace(0.0, approach_distance, straight_count + 1)
            straight_x = (
                px
                - correction_side * straight_s * math.cos(yaw)
            )
            straight_y = (
                py
                - correction_side * straight_s * math.sin(yaw)
            )
            straight_yaw = np.full_like(straight_s, yaw, dtype=float)
            second_s = np.asarray(second_plan["s"], dtype=float)
            path_x = np.concatenate((straight_x, np.asarray(second_x)[1:]))
            path_y = np.concatenate((straight_y, np.asarray(second_y)[1:]))
            path_yaw = np.concatenate((straight_yaw, np.asarray(second_yaw)[1:]))
            path_s = np.concatenate((straight_s, approach_distance + second_s[1:]))

            delta = np.concatenate(
                (
                    np.zeros(len(straight_s), dtype=float),
                    np.asarray(second_plan["delta"], dtype=float)[1:],
                )
            )
            kappa = np.concatenate(
                (
                    np.zeros(len(straight_s), dtype=float),
                    np.asarray(second_plan["kappa"], dtype=float)[1:],
                )
            )

            # If the correction point is in front, travel forward to it,
            # stop, then change to reverse for the final clothoid. If the
            # correction point is behind, both segments are reverse.
            if correction_side < 0.0:
                speed_profile = np.full(len(path_s), -speed, dtype=float)
                speed_profile[:len(straight_s)] = speed
                speed_profile[len(straight_s) - 1] = 0.0
                gear_change_s = float(approach_distance)
                maneuver_count = 2
                first_segment_direction = "forward"
            else:
                speed_profile = np.full(len(path_s), -speed, dtype=float)
                gear_change_s = None
                maneuver_count = 1
                first_segment_direction = "reverse"

            collision = (
                _first_collision(
                    path_x,
                    path_y,
                    path_yaw,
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

            fallback_candidates_tested += 1
            if collision is not None:
                fallback_rejected_collision += 1
                if fallback_first_collision is None:
                    fallback_first_collision = collision
            if steering_violation:
                fallback_rejected_steering += 1
            if rate_violation:
                fallback_rejected_rate += 1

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
                        f"Rmin={second_radius:.3f} m "
                        f"(required >= {minimum_radius:.3f} m), "
                        f"peak steering={second_max_delta:.2f} deg "
                        f"(limit {delta_limit_deg:.2f} deg), "
                        f"steering rate={second_rate:.2f} deg/s "
                        f"(limit {rate_limit_deg_s:.2f} deg/s)"
                    )
                fallback_diagnostic_paths.append(
                    {
                        "arc_ratio": float(ratio),
                        "approach_distance_m": approach_distance,
                        "correction_side": (
                            "behind" if correction_side > 0.0 else "ahead"
                        ),
                        "mode": "straight_approach",
                        "x": path_x.copy(),
                        "y": path_y.copy(),
                        "reason_code": reason_code,
                        "reason": reason,
                        "r_min": second_radius,
                        "r_min_allowed": minimum_radius,
                        "max_delta_deg": second_max_delta,
                        "delta_limit_deg": delta_limit_deg,
                        "max_steering_rate_deg_s": second_rate,
                        "steering_rate_limit_deg_s": rate_limit_deg_s,
                        "collision": collision,
                    }
                )
                continue

            combined = dict(second_plan)
            combined.update(
                {
                    "planning_mode": "straight_approach",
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
                        "correction_x": -correction_side * approach_distance,
                        "correction_y": 0.0,
                        "world_x": float(correction_world[0]),
                        "world_y": float(correction_world[1]),
                        "offset_from_start_x_m": float(
                            -correction_side * approach_distance
                        ),
                        "offset_from_start_y_m": 0.0,
                        "offset_from_goal_x": float(
                            correction_world[0] - goal_world[0]
                        ),
                        "offset_from_goal_y": float(
                            correction_world[1] - goal_world[1]
                        ),
                        "side": "behind" if correction_side > 0.0 else "ahead",
                    },
                    "goal_world": {
                        "x": float(goal_world[0]),
                        "y": float(goal_world[1]),
                    },
                    "straight_length": float(approach_distance),
                    "approach_length": float(approach_distance),
                    "correction_to_goal_length": float(second_s[-1]),
                    "gear_change_s": gear_change_s,
                    "maneuver_count": maneuver_count,
                    "first_segment_direction": first_segment_direction,
                    "r_min_first": math.inf,
                    "r_min_second": second_radius,
                    "max_delta_deg": second_max_delta,
                    "max_steering_rate_deg_s": second_rate,
                    "collision_search": {},
                }
            )
            total_length = float(combined["length"])
            fallback_feasible.append(
                (
                    total_length,
                    float(ratio),
                    approach_distance,
                    combined,
                    path_x,
                    path_y,
                    path_yaw,
                )
            )
            # The first collision-free distance is the shortest usable
            # correction point for this arcRatio; farther points are longer.
            break

    if not fallback_feasible:
        first_collision = fallback_first_collision or direct_first_collision
        detail = ""
        if first_collision:
            detail = (
                f"; first detected collision with '{first_collision['obstacle']}' "
                f"near ({first_collision['x']:.3f}, {first_collision['y']:.3f}) m"
            )
        geometry_detail = (
            f"; first fallback geometry rejection: {first_fallback_geometry_error}"
            if first_fallback_geometry_error else ""
        )
        message = (
            f"No executable straight-correction-point trajectory found: "
            f"direct candidates={len(ratios)}, direct steering failures="
            f"{direct_rejected_steering}, direct collisions="
            f"{direct_rejected_collision}; fallback candidates="
            f"{fallback_candidates_tested}, fallback steering failures="
            f"{fallback_rejected_steering}, fallback rate failures="
            f"{fallback_rejected_rate}, fallback collisions="
            f"{fallback_rejected_collision}, fallback unconstructable="
            f"{len(fallback_geometry_rejections)}{detail}{geometry_detail}"
        )
        all_diagnostic_paths = (
            direct_diagnostic_paths + fallback_diagnostic_paths
        )
        all_geometry_rejections = (
            direct_geometry_rejections + fallback_geometry_rejections
        )
        if correction_point_world is None:
            diagnostic_side = 1.0 if goal_x > 0.0 else -1.0
            diagnostic_distance = (
                approach_search_step_m
                if diagnostic_side > 0.0
                else min(
                    approach_search_max_m,
                    abs(goal_x) + approach_search_step_m,
                )
            )
            correction_point_world = (
                px - diagnostic_side * diagnostic_distance * math.cos(yaw),
                py - diagnostic_side * diagnostic_distance * math.sin(yaw),
            )
        raise CorrectionPointPlanningError(
            message,
            diagnostic_paths=all_diagnostic_paths,
            geometry_rejections=all_geometry_rejections,
            correction_point_world=correction_point_world,
            goal_world=goal_world,
        )

    fallback_feasible.sort(key=lambda item: (item[0], item[2], item[1]))
    (
        total_length,
        selected_ratio,
        selected_approach_distance,
        selected_plan,
        path_x,
        path_y,
        path_yaw,
    ) = fallback_feasible[0]
    search_info = {
        "planning_mode": "straight_approach",
        "direct_candidates_tested": len(ratios),
        "fallback_candidates_tested": fallback_candidates_tested,
        "candidates_tested": len(ratios) + fallback_candidates_tested,
        "direct_geometrically_invalid": len(direct_geometry_rejections),
        "direct_steering_limit_failures": direct_rejected_steering,
        "direct_steering_rate_failures": direct_rejected_rate,
        "direct_colliding": direct_rejected_collision,
        "fallback_steering_limit_failures": fallback_rejected_steering,
        "fallback_steering_rate_failures": fallback_rejected_rate,
        "fallback_colliding": fallback_rejected_collision,
        "fallback_collision_free": len(fallback_feasible),
        "collision_free": len(fallback_feasible),
        "selected_arc_ratio": float(selected_ratio),
        "selected_approach_distance_m": float(selected_approach_distance),
        "selected_correction_side": selected_plan["correction_point"]["side"],
        "selected_first_segment_direction": selected_plan["first_segment_direction"],
        "selected_length_m": float(total_length),
    }
    selected_plan["collision_search"] = search_info
    return selected_plan, path_x, path_y, path_yaw, search_info

