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
    compute_correction_point,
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




def _integrate_two_sequence_clothoid(
    radius: float,
    clothoid_length: float,
    arc_first: float,
    arc_second: float,
    turn_sign: int,
    sample_step: float,
):
    """Integrate two C-A-C sequences with opposite curvature signs.

    Curvature is linear on each clothoid, constant on each circular arc, and
    zero at both ends and at the junction between the two sequences.  The
    difference between the two arc lengths sets the net heading change.
    """
    if radius <= 0.0 or clothoid_length <= 0.0 or sample_step <= 0.0:
        raise ValueError("Clothoid radius, length and sample step must be positive")
    if arc_first < -1e-10 or arc_second < -1e-10:
        raise ValueError("Clothoid arc lengths must be nonnegative")
    if turn_sign not in (-1, 1):
        raise ValueError("turn_sign must be -1 or +1")

    x_values = [0.0]
    y_values = [0.0]
    theta_values = [0.0]
    curvature_values = [0.0]
    distance_values = [0.0]

    x = 0.0
    y = 0.0
    theta = 0.0
    travelled = 0.0
    peak = float(turn_sign) / float(radius)
    phases = (
        (0.0, peak, clothoid_length),
        (peak, peak, arc_first),
        (peak, 0.0, clothoid_length),
        (0.0, -peak, clothoid_length),
        (-peak, -peak, arc_second),
        (-peak, 0.0, clothoid_length),
    )

    for curvature_start, curvature_end, phase_length in phases:
        if phase_length <= 1e-10:
            continue
        count = max(1, int(math.ceil(phase_length / sample_step)))
        step = float(phase_length) / count
        for index in range(count):
            fraction_mid = (index + 0.5) / count
            curvature_mid = curvature_start + (
                curvature_end - curvature_start
            ) * fraction_mid
            theta_mid = theta + 0.5 * curvature_mid * step
            x += math.cos(theta_mid) * step
            y += math.sin(theta_mid) * step
            theta += curvature_mid * step
            travelled += step

            fraction_end = (index + 1.0) / count
            curvature_end_sample = curvature_start + (
                curvature_end - curvature_start
            ) * fraction_end
            x_values.append(x)
            y_values.append(y)
            theta_values.append(theta)
            curvature_values.append(curvature_end_sample)
            distance_values.append(travelled)

    return (
        np.asarray(x_values, dtype=float),
        np.asarray(y_values, dtype=float),
        np.asarray(theta_values, dtype=float),
        np.asarray(curvature_values, dtype=float),
        np.asarray(distance_values, dtype=float),
    )


def build_paper_correction_point_plan(
    params: dict[str, Any],
    obstacle_map: dict[str, Any] | None,
    start_pose: tuple[float, float, float],
    parking_yaw_deg: float,
    arc_ratio_min: float = 1.00,
    arc_ratio_max: float = 3.00,
    arc_ratio_step: float = 0.25,
    vehicle_length: float = 0.29,
    vehicle_width: float = 0.22,
    rear_offset: float = 0.035,
    clearance: float = 0.005,
    sample_step: float = 0.01,
    approach_search_max_m: float = 3.0,
    correction_radius_margin: float = 1.05,
):
    """Build the paper-style straight approach and two-sequence clothoid.

    goal_x/goal_y are expressed in a fixed parking frame whose +X is the
    reverse direction of the desired final vehicle heading.  The frame is
    rotated by parking_yaw_deg, never by the measured initial vehicle yaw.
    The destination therefore remains fixed when the starting vehicle yaw
    varies.

    Equations (22)-(26) of the cited paper calculate the correction point in
    the goal-centred frame.  A short one-dimensional refinement moves that
    point only along the initial vehicle heading, compensating for the
    discretized curvature integration while keeping the straight approach.
    Two opposite-sign C-A-C sequences then connect the correction point to
    the fixed goal and satisfy both endpoint headings.
    """
    numeric = (
        parking_yaw_deg,
        arc_ratio_min,
        arc_ratio_max,
        arc_ratio_step,
        vehicle_length,
        vehicle_width,
        rear_offset,
        clearance,
        sample_step,
        approach_search_max_m,
        correction_radius_margin,
    )
    if not all(math.isfinite(float(value)) for value in numeric):
        raise ValueError("Parking-frame planner parameters must be finite")
    if arc_ratio_min <= 0.0 or arc_ratio_max < arc_ratio_min or arc_ratio_step <= 0.0:
        raise ValueError("Invalid arc-ratio search range")
    if not math.isclose(
        (arc_ratio_max - arc_ratio_min) / arc_ratio_step,
        round((arc_ratio_max - arc_ratio_min) / arc_ratio_step),
        abs_tol=1e-8,
    ):
        raise ValueError("Arc-ratio range must be divisible by the search step")
    if vehicle_length <= 0.0 or vehicle_width <= 0.0:
        raise ValueError("Vehicle dimensions must be positive")
    if not 0.0 <= rear_offset < vehicle_length:
        raise ValueError("rear axle offset must be in [0, vehicle_length)")
    if clearance < 0.0 or sample_step <= 0.0:
        raise ValueError("Collision clearance must be nonnegative and sample step positive")
    if approach_search_max_m <= 0.0 or correction_radius_margin < 1.0:
        raise ValueError("Invalid correction-point distance or radius margin")
    if obstacle_map is not None and obstacle_map.get("frame_id") is None:
        raise ValueError("Obstacle map has no frame_id")

    px, py, initial_yaw = (float(value) for value in start_pose)
    goal_x = float(params.get("goal_x", 1.75))
    goal_y = float(params.get("goal_y", 0.0))
    parking_yaw = math.radians(float(parking_yaw_deg))
    initial_yaw_error = math.atan2(
        math.sin(initial_yaw - parking_yaw),
        math.cos(initial_yaw - parking_yaw),
    )
    initial_yaw_error_deg = math.degrees(initial_yaw_error)
    if abs(initial_yaw_error_deg) > 20.0 + 1e-8:
        raise ValueError(
            "Initial heading relative to parking direction must be within "
            f"+/-20 deg; measured difference is {initial_yaw_error_deg:+.2f} deg"
        )

    ds = float(params["ds"])
    speed = float(params["constant_speed_mps"])
    curve_speed = float(
        params.get("correction_clothoid_speed_mps", speed)
    )
    wheelbase = float(params["wheelbase"])
    delta_limit_deg = float(params["delta_max_deg"])
    steering_rate_limit_deg_s = float(
        params.get("max_steering_rate_deg_s", 45.0)
    )
    if not all(
        math.isfinite(value)
        for value in (
            px, py, initial_yaw, goal_x, goal_y, parking_yaw, ds, speed,
            curve_speed, wheelbase, delta_limit_deg, steering_rate_limit_deg_s,
        )
    ):
        raise ValueError("Parking goal, pose and vehicle parameters must be finite")
    if ds <= 0.0 or speed <= 0.0 or curve_speed <= 0.0 or wheelbase <= 0.0:
        raise ValueError("Sampling distance, speeds and wheelbase must be positive")
    if not 0.0 < delta_limit_deg < 45.0 or steering_rate_limit_deg_s <= 0.0:
        raise ValueError("Invalid steering angle or steering-rate limit")

    # The parking-frame basis is fixed by the desired final heading.
    # +X in goal_x/goal_y is the vehicle's reverse-travel direction.
    reverse_heading = parking_yaw + math.pi
    reverse_cos = math.cos(reverse_heading)
    reverse_sin = math.sin(reverse_heading)
    goal_world = (
        px + reverse_cos * goal_x - reverse_sin * goal_y,
        py + reverse_sin * goal_x + reverse_cos * goal_y,
    )

    # In a goal-centred frame whose +X is the desired final body heading,
    # the initial rear axle has coordinates (goal_x, goal_y).
    correction = compute_correction_point(
        initial_x=goal_x,
        initial_y=goal_y,
        initial_yaw=initial_yaw_error,
        wheelbase=wheelbase,
        delta_max_deg=delta_limit_deg,
        clothoid_speed_mps=curve_speed,
        max_steering_rate_deg_s=steering_rate_limit_deg_s,
    )
    paper_correction = np.array(
        [float(correction["correction_x"]), float(correction["correction_y"])],
        dtype=float,
    )
    start_in_parking_frame = np.array([goal_x, goal_y], dtype=float)
    body_heading = np.array(
        [math.cos(initial_yaw_error), math.sin(initial_yaw_error)],
        dtype=float,
    )
    paper_offset = paper_correction - start_in_parking_frame
    paper_distance = float(np.dot(paper_offset, body_heading))
    paper_cross_track = float(
        -body_heading[1] * paper_offset[0]
        + body_heading[0] * paper_offset[1]
    )
    if abs(paper_cross_track) > 0.002:
        raise ValueError(
            "Article correction point is not on the initial straight approach "
            f"(cross-track={paper_cross_track:.4f} m)"
        )
    if abs(paper_distance) > approach_search_max_m:
        raise ValueError(
            f"Paper correction point requires {abs(paper_distance):.2f} m "
            f"of straight approach, exceeding approach_search_max_m="
            f"{approach_search_max_m:.2f} m"
        )

    minimum_radius = wheelbase / math.tan(math.radians(delta_limit_deg))
    radius = minimum_radius * correction_radius_margin
    clothoid_length = float(correction["Lmin"])
    if clothoid_length <= 0.0:
        raise ValueError("Paper calculation returned a nonpositive clothoid length")

    # The complete path starts at the real rear axle and ends at the fixed
    # parking goal.  Search each configured arcRatio as a deterministic
    # initial guess for the free arc length; the shooting correction solves
    # the exact endpoint while preserving the paper-derived correction line.
    ratios = [
        round(
            arc_ratio_min + index * arc_ratio_step,
            8,
        )
        for index in range(
            int(round((arc_ratio_max - arc_ratio_min) / arc_ratio_step)) + 1
        )
    ]
    rectangles = obstacle_map["rectangles"] if obstacle_map is not None else []
    direction_parking = math.atan2(math.sin(initial_yaw_error), math.cos(initial_yaw_error))
    heading_change = -direction_parking
    turn_signs = (1, -1)

    def target_in_reverse_frame(distance: float) -> np.ndarray:
        correction_xy = (
            start_in_parking_frame
            + float(distance) * body_heading
        )
        dx = -float(correction_xy[0])
        dy = -float(correction_xy[1])
        reverse_start_yaw = initial_yaw_error + math.pi
        cosine = math.cos(reverse_start_yaw)
        sine = math.sin(reverse_start_yaw)
        return np.array(
            [cosine * dx + sine * dy, -sine * dx + cosine * dy],
            dtype=float,
        )

    def make_curve(base_arc: float, turn_sign: int):
        arc_difference = heading_change * radius / float(turn_sign)
        arc_first = base_arc + max(0.0, arc_difference)
        arc_second = base_arc + max(0.0, -arc_difference)
        return _integrate_two_sequence_clothoid(
            radius,
            clothoid_length,
            arc_first,
            arc_second,
            turn_sign,
            ds,
        ), arc_first, arc_second

    def solve_for_seed(
        start_distance: float,
        start_base_arc: float,
        turn_sign: int,
    ):
        distance = float(start_distance)
        base_arc = max(0.0, float(start_base_arc))
        distance_low = max(-approach_search_max_m, paper_distance - 0.30)
        distance_high = min(approach_search_max_m, paper_distance + 0.30)
        base_high = max(3.0, 4.0 * abs(paper_distance))
        distance = min(distance_high, max(distance_low, distance))
        base_arc = min(base_high, base_arc)

        def evaluate(candidate_distance: float, candidate_base: float):
            target = target_in_reverse_frame(candidate_distance)
            curve, arc_first, arc_second = make_curve(candidate_base, turn_sign)
            x_local, y_local = curve[0], curve[1]
            residual = np.array(
                [float(x_local[-1]) - target[0], float(y_local[-1]) - target[1]],
                dtype=float,
            )
            return residual, curve, arc_first, arc_second

        for _ in range(45):
            residual, curve, arc_first, arc_second = evaluate(distance, base_arc)
            norm = float(np.linalg.norm(residual))
            if norm <= 0.002:
                return (
                    distance,
                    base_arc,
                    curve,
                    arc_first,
                    arc_second,
                    norm,
                )

            distance_step = 1e-4
            base_step = 1e-4
            residual_distance, _, _, _ = evaluate(
                min(distance_high, distance + distance_step), base_arc
            )
            actual_distance_step = min(distance_high, distance + distance_step) - distance
            residual_base, _, _, _ = evaluate(
                distance, min(base_high, base_arc + base_step)
            )
            actual_base_step = min(base_high, base_arc + base_step) - base_arc
            if actual_distance_step <= 1e-12 or actual_base_step <= 1e-12:
                return None
            jacobian = np.column_stack(
                (
                    (residual_distance - residual) / actual_distance_step,
                    (residual_base - residual) / actual_base_step,
                )
            )
            try:
                step_vector = np.linalg.lstsq(
                    jacobian, -residual, rcond=None
                )[0]
            except np.linalg.LinAlgError:
                return None

            improved = False
            for scale in (1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125):
                next_distance = distance + scale * float(step_vector[0])
                next_base = base_arc + scale * float(step_vector[1])
                if not (
                    distance_low <= next_distance <= distance_high
                    and 0.0 <= next_base <= base_high
                ):
                    continue
                next_residual, _, _, _ = evaluate(next_distance, next_base)
                if float(np.linalg.norm(next_residual)) < norm:
                    distance = next_distance
                    base_arc = next_base
                    improved = True
                    break
            if not improved:
                return None
        return None

    feasible = []
    diagnostic_paths = []
    geometry_rejections = []
    rejected_collision = 0
    rejected_rate = 0
    rejected_steering = 0
    first_collision = None
    candidates_tested = 0
    solved_keys = set()
    for ratio in ratios:
        # Keep the ratio search fast and deterministic.  Different seeds help
        # the shooting solver converge to distinct valid branches.
        base_seeds = (
            max(ds, clothoid_length * float(ratio)),
            max(ds, 0.25 * abs(paper_distance)),
            max(ds, 0.50 * abs(paper_distance)),
        )
        for turn_sign in turn_signs:
            for base_seed in base_seeds:
                solution = solve_for_seed(
                    paper_distance,
                    base_seed,
                    turn_sign,
                )
                if solution is None:
                    continue
                (
                    signed_approach,
                    base_arc,
                    curve,
                    arc_first,
                    arc_second,
                    endpoint_residual,
                ) = solution
                candidates_tested += 1

                # Deduplicate converged shooting solutions from the
                # different arc-ratio initial guesses.
                solution_key = (
                    round(signed_approach, 3),
                    round(base_arc, 3),
                    int(turn_sign),
                )
                if solution_key in solved_keys:
                    continue
                solved_keys.add(solution_key)

                curve_x, curve_y, curve_theta, curve_kappa, curve_s = curve
                correction_local = (
                    start_in_parking_frame
                    + signed_approach * body_heading
                )
                parking_cos = math.cos(parking_yaw)
                parking_sin = math.sin(parking_yaw)
                correction_world = (
                    goal_world[0]
                    + parking_cos * float(correction_local[0])
                    - parking_sin * float(correction_local[1]),
                    goal_world[1]
                    + parking_sin * float(correction_local[0])
                    + parking_cos * float(correction_local[1]),
                )
                along_world_x = correction_world[0] - px
                along_world_y = correction_world[1] - py
                actual_approach_distance = math.hypot(
                    along_world_x, along_world_y
                )
                if actual_approach_distance <= 0.01:
                    geometry_rejections.append(
                        {
                            "arc_ratio": float(ratio),
                            "reason": "Correction point is too close to the start pose",
                        }
                    )
                    continue

                projection = (
                    along_world_x * math.cos(initial_yaw)
                    + along_world_y * math.sin(initial_yaw)
                )
                lateral = (
                    -along_world_x * math.sin(initial_yaw)
                    + along_world_y * math.cos(initial_yaw)
                )
                if (
                    abs(lateral) > 0.002
                    or abs(projection - signed_approach) > 0.002
                ):
                    geometry_rejections.append(
                        {
                            "arc_ratio": float(ratio),
                            "reason": (
                                "Refined correction point left the initial "
                                "straight-approach line"
                            ),
                        }
                    )
                    continue

                # Transform the solved curve from the reverse-travel frame
                # into odom.  Its initial body yaw is the measured robot yaw;
                # its final body yaw is parking_yaw_deg.
                reverse_world_yaw = initial_yaw + math.pi
                reverse_cos = math.cos(reverse_world_yaw)
                reverse_sin = math.sin(reverse_world_yaw)
                curve_world_x = (
                    correction_world[0]
                    + reverse_cos * curve_x
                    - reverse_sin * curve_y
                )
                curve_world_y = (
                    correction_world[1]
                    + reverse_sin * curve_x
                    + reverse_cos * curve_y
                )
                curve_world_yaw = initial_yaw + curve_theta
                yaw_turns = round(
                    (parking_yaw - float(curve_world_yaw[-1]))
                    / (2.0 * math.pi)
                )
                curve_world_yaw = curve_world_yaw + yaw_turns * 2.0 * math.pi

                straight_count = max(
                    2, int(math.ceil(actual_approach_distance / ds))
                )
                straight_s = np.linspace(
                    0.0, actual_approach_distance, straight_count + 1
                )
                straight_x = px + (
                    straight_s * math.cos(initial_yaw)
                    * (1.0 if projection >= 0.0 else -1.0)
                )
                straight_y = py + (
                    straight_s * math.sin(initial_yaw)
                    * (1.0 if projection >= 0.0 else -1.0)
                )
                straight_yaw = np.full_like(
                    straight_s, initial_yaw, dtype=float
                )

                path_x = np.concatenate(
                    (straight_x, np.asarray(curve_world_x)[1:])
                )
                path_y = np.concatenate(
                    (straight_y, np.asarray(curve_world_y)[1:])
                )
                path_yaw = np.concatenate(
                    (straight_yaw, np.asarray(curve_world_yaw)[1:])
                )
                path_s = np.concatenate(
                    (straight_s, actual_approach_distance + curve_s[1:])
                )

                curve_delta = -np.arctan(wheelbase * curve_kappa)
                delta = np.concatenate(
                    (np.zeros(len(straight_s), dtype=float), curve_delta[1:])
                )
                kappa = np.concatenate(
                    (np.zeros(len(straight_s), dtype=float), curve_kappa[1:])
                )
                delta_ds = np.gradient(delta, path_s)
                rate_deg_s = math.degrees(
                    float(np.max(np.abs(delta_ds)))
                    * curve_speed
                )
                max_delta_deg = math.degrees(
                    float(np.max(np.abs(delta)))
                )

                endpoint_error = math.hypot(
                    float(path_x[-1]) - goal_world[0],
                    float(path_y[-1]) - goal_world[1],
                )
                heading_error = abs(
                    math.atan2(
                        math.sin(float(path_yaw[-1]) - parking_yaw),
                        math.cos(float(path_yaw[-1]) - parking_yaw),
                    )
                )
                if endpoint_error > 0.005 or heading_error > math.radians(0.25):
                    geometry_rejections.append(
                        {
                            "arc_ratio": float(ratio),
                            "reason": (
                                f"Connector endpoint mismatch: position="
                                f"{endpoint_error:.4f} m, heading="
                                f"{math.degrees(heading_error):.3f} deg"
                            ),
                        }
                    )
                    continue

                steering_violation = (
                    max_delta_deg > delta_limit_deg + 1e-6
                    or radius + 1e-9 < minimum_radius * correction_radius_margin
                )
                rate_violation = rate_deg_s > steering_rate_limit_deg_s + 1e-6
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
                if collision is not None and first_collision is None:
                    first_collision = collision
                rejected_collision += int(collision is not None)
                rejected_steering += int(steering_violation)
                rejected_rate += int(rate_violation)

                if collision is not None or steering_violation or rate_violation:
                    if collision is not None and (steering_violation or rate_violation):
                        reason_code = "steering_and_collision"
                    elif collision is not None:
                        reason_code = "collision"
                    else:
                        reason_code = "steering_limit"
                    reason_parts = []
                    if collision is not None:
                        reason_parts.append(
                            f"collision with {collision['obstacle']}"
                        )
                    if steering_violation:
                        reason_parts.append(
                            f"steering {max_delta_deg:.2f} deg "
                            f"(limit {delta_limit_deg:.2f} deg)"
                        )
                    if rate_violation:
                        reason_parts.append(
                            f"steering rate {rate_deg_s:.2f} deg/s "
                            f"(limit {steering_rate_limit_deg_s:.2f} deg/s)"
                        )
                    diagnostic_paths.append(
                        {
                            "arc_ratio": float(ratio),
                            "mode": "paper_correction",
                            "x": np.asarray(path_x, dtype=float).copy(),
                            "y": np.asarray(path_y, dtype=float).copy(),
                            "reason_code": reason_code,
                            "reason": "; ".join(reason_parts),
                            "r_min": float(radius),
                            "r_min_allowed": float(minimum_radius),
                            "max_delta_deg": float(max_delta_deg),
                            "delta_limit_deg": float(delta_limit_deg),
                            "max_steering_rate_deg_s": float(rate_deg_s),
                            "steering_rate_limit_deg_s": float(
                                steering_rate_limit_deg_s
                            ),
                            "collision": collision,
                        }
                    )
                    continue

                forward_approach = projection > 0.0
                speed_profile = np.full(
                    len(path_s), -curve_speed, dtype=float
                )
                if forward_approach:
                    speed_profile[:len(straight_s)] = speed
                    speed_profile[len(straight_s) - 1] = 0.0
                else:
                    speed_profile[:len(straight_s)] = -speed
                plan = {
                    "planning_mode": "paper_correction",
                    "s": path_s,
                    "x": path_x,
                    "y": path_y,
                    "theta": path_yaw,
                    "theta_path": path_yaw - math.pi,
                    "kappa": kappa,
                    "delta": delta,
                    "delta_ds": delta_ds,
                    "v": speed_profile,
                    "length": float(path_s[-1]),
                    "end_x": float(goal_x),
                    "end_y": float(goal_y),
                    "endpoint_error": float(endpoint_error),
                    "Rmin": float(radius),
                    "Rmin_allowed": float(minimum_radius),
                    "Lmin": float(clothoid_length),
                    "Larc_first": float(arc_first),
                    "Larc_second": float(arc_second),
                    "max_delta_deg": float(max_delta_deg),
                    "max_steering_rate_deg_s": float(rate_deg_s),
                    "constant_speed_mps": float(curve_speed),
                    "approach_speed_mps": float(speed),
                    "arcRatio": float(ratio),
                    "parking_yaw_deg": float(parking_yaw_deg),
                    "initial_yaw_error_deg": float(initial_yaw_error_deg),
                    "correction_point": {
                        "correction_x": float(correction_local[0]),
                        "correction_y": float(correction_local[1]),
                        "paper_correction_x": float(paper_correction[0]),
                        "paper_correction_y": float(paper_correction[1]),
                        "world_x": float(correction_world[0]),
                        "world_y": float(correction_world[1]),
                        "offset_from_start_x_m": float(along_world_x),
                        "offset_from_start_y_m": float(along_world_y),
                        "offset_from_goal_x": float(correction_world[0] - goal_world[0]),
                        "offset_from_goal_y": float(correction_world[1] - goal_world[1]),
                        "paper_refinement_m": float(signed_approach - paper_distance),
                        "side": "ahead" if forward_approach else "behind",
                    },
                    "goal_world": {
                        "x": float(goal_world[0]),
                        "y": float(goal_world[1]),
                    },
                    "straight_length": float(actual_approach_distance),
                    "approach_length": float(actual_approach_distance),
                    "correction_to_goal_length": float(curve_s[-1]),
                    "gear_change_s": (
                        float(actual_approach_distance)
                        if forward_approach else None
                    ),
                    "maneuver_count": 2 if forward_approach else 1,
                    "first_segment_direction": (
                        "forward" if forward_approach else "reverse"
                    ),
                    "r_min_first": math.inf,
                    "r_min_second": float(radius),
                    "collision_search": {},
                }
                feasible.append(
                    (
                        float(path_s[-1]),
                        float(ratio),
                        plan,
                        path_x,
                        path_y,
                        path_yaw,
                    )
                )

    if not feasible:
        first_collision_text = ""
        if first_collision is not None:
            first_collision_text = (
                f"; first collision with {first_collision['obstacle']} "
                f"near ({first_collision['x']:.3f}, {first_collision['y']:.3f}) m"
            )
        summary = (
            f"No executable paper correction-point path: "
            f"arcRatio seeds={len(ratios)}, solved candidates={candidates_tested}, "
            f"geometric rejects={len(geometry_rejections)}, "
            f"steering failures={rejected_steering}, rate failures={rejected_rate}, "
            f"collisions={rejected_collision}{first_collision_text}"
        )
        raise CorrectionPointPlanningError(
            summary,
            diagnostic_paths,
            geometry_rejections,
            (
                float(goal_world[0] + math.cos(parking_yaw) * paper_correction[0]
                      - math.sin(parking_yaw) * paper_correction[1]),
                float(goal_world[1] + math.sin(parking_yaw) * paper_correction[0]
                      + math.cos(parking_yaw) * paper_correction[1]),
            ),
            (float(goal_world[0]), float(goal_world[1])),
        )

    feasible.sort(key=lambda item: (item[0], item[1]))
    _, selected_ratio, selected_plan, path_x, path_y, path_yaw = feasible[0]
    search_info = {
        "planning_mode": "paper_correction",
        "candidates_tested": int(candidates_tested),
        "collision_free": len(feasible),
        "selected_arc_ratio": float(selected_ratio),
        "selected_length_m": float(selected_plan["length"]),
        "initial_yaw_error_deg": float(initial_yaw_error_deg),
        "paper_correction_point": {
            "x": float(paper_correction[0]),
            "y": float(paper_correction[1]),
        },
        "refined_approach_m": float(
            selected_plan["correction_point"]["offset_from_start_x_m"]
            * math.cos(initial_yaw)
            + selected_plan["correction_point"]["offset_from_start_y_m"]
            * math.sin(initial_yaw)
        ),
    }
    selected_plan["collision_search"] = search_info
    return selected_plan, path_x, path_y, path_yaw, search_info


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

