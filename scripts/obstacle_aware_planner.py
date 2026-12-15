#!/usr/bin/env python3
"""Obstacle-aware reverse double-clothoid selection and 2-D footprint checks."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from clothoid_planner import build_plan, transform_plan_to_pose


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
    """Build the paper-style straight + reverse double-clothoid parking path.

    goal_x/goal_y are the end-point coordinates relative to the initial pose
    in the reverse-path frame: +X points opposite the vehicle's forward axis.
    The final body heading is parallel to the initial body heading.

    The first straight segment goes to the correction point. If that point is
    ahead of the initial vehicle in its body frame, the first segment is
    forward and a gear change is needed. Otherwise the entire manoeuvre is
    reverse. The second segment is generated by the existing double-clothoid
    planner and is always reverse.
    """
    from clothoid_planner import compute_correction_point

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
    clothoid_speed = float(params.get("correction_clothoid_speed_mps", speed))
    yaw_rate = float(params.get("max_steering_rate_deg_s", 45.0))
    if not all(math.isfinite(v) for v in (goal_x, goal_y, ds, speed, clothoid_speed, yaw_rate)):
        raise ValueError("Goal and correction-point parameters must be finite")
    if ds <= 0.0 or speed <= 0.0:
        raise ValueError("ds and constant_speed_mps must be positive")
    if clothoid_speed <= 0.0 or yaw_rate <= 0.0:
        raise ValueError("Correction clothoid speed and steering rate must be positive")

    px, py, yaw = (float(value) for value in start_pose)
    if not all(math.isfinite(value) for value in (px, py, yaw)):
        raise ValueError("Start odometry pose must be finite")
    # In the paper's goal-aligned frame the initial rear axle is
    # (goal_x, goal_y); the final body heading is parallel to the initial one.
    correction = compute_correction_point(
        initial_x=goal_x,
        initial_y=goal_y,
        initial_yaw=0.0,
        wheelbase=float(params["wheelbase"]),
        delta_max_deg=float(params["delta_max_deg"]),
        clothoid_speed_mps=clothoid_speed,
        max_steering_rate_deg_s=yaw_rate,
    )
    correction_x = float(correction["correction_x"])
    correction_y = float(correction["correction_y"])

    # Convert the goal-aligned correction point to the initial body frame.
    # The goal is at (-goal_x, -goal_y) in this frame.
    correction_from_start_body = (
        correction_x - goal_x,
        correction_y - goal_y,
    )
    straight_length = math.hypot(*correction_from_start_body)
    forward_first = correction_from_start_body[0] > 1e-6
    first_direction = 1.0 if forward_first else -1.0

    cosine = math.cos(yaw)
    sine = math.sin(yaw)

    def body_vector_to_world(vx: float, vy: float) -> tuple[float, float]:
        return (
            px + cosine * vx - sine * vy,
            py + sine * vx + cosine * vy,
        )

    correction_world = body_vector_to_world(*correction_from_start_body)
    goal_world = body_vector_to_world(-goal_x, -goal_y)

    # In the reverse-travel frame (+X points opposite body-forward), the
    # correction-to-goal endpoint is precisely (correction_x, correction_y).
    if abs(correction_x) <= 1e-6 and abs(correction_y) <= 1e-6:
        raise ValueError("Correction point coincides with the parking endpoint")
    if correction_x <= 0.0:
        raise ValueError(
            "The correction point is not ahead of the parking endpoint in the "
            "reverse-travel frame; this geometry cannot form the requested "
            "reverse double-clothoid."
        )

    if obstacle_map is None:
        ratios = [float(params.get("arcRatio", 1.0))]
        rectangles = []
    else:
        count = int(round((arc_ratio_max - arc_ratio_min) / arc_ratio_step))
        ratios = [
            round(arc_ratio_min + index * arc_ratio_step, 8)
            for index in range(count + 1)
        ]
        if not math.isclose(ratios[-1], arc_ratio_max, abs_tol=1e-8):
            raise ValueError("Arc-ratio range must be divisible by the search step")
        rectangles = obstacle_map["rectangles"]

    feasible = []
    rejected_geometry = 0
    rejected_collision = 0
    rejected_steering = 0
    first_collision = None
    first_geometry_error = None
    geometry_rejections = []
    diagnostic_paths = []

    for ratio in ratios:
        clothoid_params = dict(params)
        clothoid_params.update(
            {
                "x0": 0.0,
                "y0": 0.0,
                "xf": correction_x,
                "yf": correction_y,
                "theta0": 0.0,
                "arcRatio": ratio,
            }
        )
        try:
            # Build the mathematical curve even if its curvature exceeds the
            # car's physical steering limit. This is diagnostic only; the
            # candidate is classified below and can never become an active plan.
            clothoid = build_plan(
                clothoid_params,
                enforce_vehicle_limits=False,
            )
            final_x, final_y, final_yaw = transform_plan_to_pose(
                clothoid, (correction_world[0], correction_world[1], yaw)
            )
        except (ValueError, FloatingPointError, OverflowError) as exc:
            rejected_geometry += 1
            geometry_rejections.append(
                {"arc_ratio": float(ratio), "reason": str(exc)}
            )
            if first_geometry_error is None:
                first_geometry_error = str(exc)
            continue

        # Straight approach, sampled at the requested spatial resolution.
        if straight_length > 1e-6:
            straight_count = max(2, int(math.ceil(straight_length / ds)))
            straight_fraction = np.linspace(0.0, 1.0, straight_count + 1)
            straight_x = px + straight_fraction * (
                correction_world[0] - px
            )
            straight_y = py + straight_fraction * (
                correction_world[1] - py
            )
            straight_yaw = np.full_like(straight_x, yaw, dtype=float)
            straight_s = np.linspace(0.0, straight_length, straight_count + 1)
        else:
            straight_x = np.asarray([px], dtype=float)
            straight_y = np.asarray([py], dtype=float)
            straight_yaw = np.asarray([yaw], dtype=float)
            straight_s = np.asarray([0.0], dtype=float)

        # Remove the duplicate correction-point sample at the join.
        path_x = np.concatenate((straight_x, np.asarray(final_x)[1:]))
        path_y = np.concatenate((straight_y, np.asarray(final_y)[1:]))
        path_yaw = np.concatenate((straight_yaw, np.asarray(final_yaw)[1:]))
        path_s = np.concatenate((straight_s, straight_length + clothoid["s"][1:]))
        delta = np.concatenate((
            np.zeros(len(straight_x), dtype=float),
            np.asarray(clothoid["delta"], dtype=float)[1:],
        ))
        kappa = np.concatenate((
            np.zeros(len(straight_x), dtype=float),
            np.asarray(clothoid["kappa"], dtype=float)[1:],
        ))
        speed_profile = np.concatenate((
            np.full(len(straight_x), first_direction * speed, dtype=float),
            np.full(len(clothoid["s"]) - 1, -speed, dtype=float),
        ))
        # A zero-speed waypoint makes the direction change explicit in the
        # reference profile. The controller also enforces a measured stop.
        if forward_first and len(straight_x) > 1:
            speed_profile[len(straight_x) - 1] = 0.0

        collision = (
            _first_collision(
                path_x, path_y, path_yaw, rectangles,
                vehicle_length, vehicle_width, rear_offset,
                clearance, sample_step,
            )
            if rectangles
            else None
        )
        r_min = float(clothoid["Rmin"])
        r_min_allowed = float(clothoid["Rmin_allowed"])
        max_delta_deg = float(clothoid["max_delta_deg"])
        delta_limit_deg = float(params["delta_max_deg"])
        radius_violation = (
            math.isfinite(r_min)
            and r_min + 1e-9 < r_min_allowed
        )
        angle_violation = max_delta_deg > delta_limit_deg + 1e-7
        steering_violation = radius_violation or angle_violation

        if collision is not None:
            rejected_collision += 1
            if first_collision is None:
                first_collision = collision
        if steering_violation:
            rejected_steering += 1

        if collision is not None or steering_violation:
            if collision is not None and steering_violation:
                reason_code = "steering_and_collision"
                reason = "steering limit and obstacle collision"
            elif collision is not None:
                reason_code = "collision"
                reason = (
                    f"collision with {collision['obstacle']} near "
                    f"({collision['x']:.2f}, {collision['y']:.2f}) m"
                )
            else:
                reason_code = "steering_limit"
                reason = (
                    f"Rmin={r_min:.3f} m (required >= {r_min_allowed:.3f} m), "
                    f"peak steering={max_delta_deg:.2f} deg "
                    f"(limit {delta_limit_deg:.2f} deg)"
                )

            diagnostic_paths.append(
                {
                    "arc_ratio": float(ratio),
                    "x": np.asarray(path_x, dtype=float).copy(),
                    "y": np.asarray(path_y, dtype=float).copy(),
                    "reason_code": reason_code,
                    "reason": reason,
                    "r_min": r_min,
                    "r_min_allowed": r_min_allowed,
                    "max_delta_deg": max_delta_deg,
                    "delta_limit_deg": delta_limit_deg,
                    "collision": collision,
                }
            )
            continue

        combined = dict(clothoid)
        combined.update(
            {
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
                "end_x": float(correction_x),
                "end_y": float(correction_y),
                "endpoint_error": math.hypot(
                    float(path_x[-1]) - goal_world[0],
                    float(path_y[-1]) - goal_world[1],
                ),
                "arcRatio": float(ratio),
                "correction_point": {
                    **correction,
                    "world_x": float(correction_world[0]),
                    "world_y": float(correction_world[1]),
                    "start_body_x": float(correction_from_start_body[0]),
                    "start_body_y": float(correction_from_start_body[1]),
                },
                "goal_world": {
                    "x": float(goal_world[0]),
                    "y": float(goal_world[1]),
                },
                "straight_length": float(straight_length),
                "gear_change_s": float(straight_length) if forward_first else None,
                "maneuver_count": 2 if forward_first else 1,
                "first_segment_direction": "forward" if forward_first else "reverse",
                "correction_clothoid_speed_mps": float(clothoid_speed),
                "collision_search": {},
            }
        )
        feasible.append((float(combined["length"]), ratio, combined, path_x, path_y, path_yaw))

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
            f"No executable correction-point trajectory found: tested "
            f"{len(ratios)} arcRatio values; steering-limit failures="
            f"{rejected_steering}, collisions={rejected_collision}, "
            f"unconstructable geometries={rejected_geometry}; "
            f"renderable failed trajectories={len(diagnostic_paths)}"
            f"{detail}{geometry_detail}"
        )
        raise CorrectionPointPlanningError(
            message,
            diagnostic_paths=diagnostic_paths,
            geometry_rejections=geometry_rejections,
            correction_point_world=correction_world,
            goal_world=goal_world,
        )

    feasible.sort(key=lambda item: (item[0], item[1]))
    length, ratio, plan, path_x, path_y, path_yaw = feasible[0]
    plan["collision_search"] = {
        "candidates_tested": len(ratios),
        "geometrically_invalid": rejected_geometry,
        "colliding": rejected_collision,
        "collision_free": len(feasible),
        "selected_arc_ratio": float(ratio),
        "selected_length_m": float(length),
    }
    return plan, path_x, path_y, path_yaw, plan["collision_search"]
