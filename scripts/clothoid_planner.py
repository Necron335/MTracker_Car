#!/usr/bin/env python3
"""Generate a reverse-driving two-sequence clothoid for MTracker Car.

The path parameter s increases in the direction of physical reverse travel.
The vehicle body heading remains opposite to the path travel tangent. Curvature
is converted to the physical virtual-front-wheel steering angle using

delta = -atan(wheelbase * curvature).

All distances are metres, speeds are m/s, and angles are radians unless a
parameter name explicitly says degrees.
"""

from __future__ import annotations

import math
from typing import Dict

import numpy as np


def _append_piece(s_values, k_values, length: float, ds: float, curvature_fn) -> None:
    """Append a curvature-defined piece, omitting its duplicate first sample."""
    if length <= 1e-12:
        return

    count = max(1, int(math.ceil(length / ds)))
    local_s = np.linspace(0.0, length, count + 1)
    local_k = np.asarray(curvature_fn(local_s), dtype=float)

    s0 = float(s_values[-1])
    s_values.extend((s0 + local_s[1:]).tolist())
    k_values.extend(local_k[1:].tolist())


def _append_clothoid_sequence(
    s_values,
    k_values,
    radius: float,
    clothoid_length: float,
    arc_length: float,
    turn_sign: int,
    ds: float,
) -> None:
    """Append clothoid ramp-up, circular arc and clothoid ramp-down."""
    curvature_rate = float(turn_sign) / (float(radius) * float(clothoid_length))

    _append_piece(
        s_values,
        k_values,
        clothoid_length,
        ds,
        lambda local_s: curvature_rate * local_s,
    )
    _append_piece(
        s_values,
        k_values,
        arc_length,
        ds,
        lambda local_s: np.full_like(local_s, float(turn_sign) / float(radius)),
    )
    _append_piece(
        s_values,
        k_values,
        clothoid_length,
        ds,
        lambda local_s: curvature_rate * (float(clothoid_length) - local_s),
    )


def build_plan(p: Dict[str, float]) -> Dict[str, np.ndarray | float]:
    """Build a reverse path and a constant negative speed reference.

    ``theta`` is the vehicle BODY yaw, not the reverse travel tangent. The
    position therefore integrates opposite to the body heading while s grows.
    ``turnSign`` describes curvature when looking along the reverse travel
    direction: +1 is a left bend and -1 is a right bend.
    """
    required = (
        "wheelbase",
        "delta_max_deg",
        "d0",
        "Rmin1",
        "Lmin1",
        "Larc1",
        "turnSign1",
        "Rmin2",
        "Lmin2",
        "Larc2",
        "turnSign2",
        "ds",
        "x0",
        "y0",
        "theta0",
        "constant_speed_mps",
    )
    missing = [name for name in required if name not in p]
    if missing:
        raise ValueError("Missing planner parameters: " + ", ".join(missing))

    numeric_names = [name for name in required if name not in ("turnSign1", "turnSign2")]
    for name in numeric_names:
        if not math.isfinite(float(p[name])):
            raise ValueError(f"Planner parameter {name} must be finite")

    wheelbase = float(p["wheelbase"])
    delta_max_deg = float(p["delta_max_deg"])
    delta_max = math.radians(delta_max_deg)
    d0 = float(p["d0"])
    ds = float(p["ds"])
    radius1 = float(p["Rmin1"])
    radius2 = float(p["Rmin2"])
    clothoid1 = float(p["Lmin1"])
    clothoid2 = float(p["Lmin2"])
    arc1 = float(p["Larc1"])
    arc2 = float(p["Larc2"])
    sign1 = int(p["turnSign1"])
    sign2 = int(p["turnSign2"])
    constant_speed = float(p["constant_speed_mps"])

    if wheelbase <= 0.0:
        raise ValueError("wheelbase must be positive")
    if not 0.0 < delta_max_deg < 45.0:
        raise ValueError("delta_max_deg must be between 0 and 45 degrees")
    if ds <= 0.0:
        raise ValueError("ds must be positive")
    if d0 < 0.0:
        raise ValueError("d0 must be nonnegative")
    if radius1 <= 0.0 or radius2 <= 0.0:
        raise ValueError("Rmin1 and Rmin2 must be positive")
    if clothoid1 <= 0.0 or clothoid2 <= 0.0:
        raise ValueError("Lmin1 and Lmin2 must be positive")
    if arc1 < 0.0 or arc2 < 0.0:
        raise ValueError("Larc1 and Larc2 must be nonnegative")
    if sign1 not in (-1, 1) or sign2 not in (-1, 1):
        raise ValueError("turnSign1 and turnSign2 must be -1 or +1")
    if constant_speed <= 0.0:
        raise ValueError("constant_speed_mps must be a positive speed magnitude")

    minimum_allowed_radius = wheelbase / math.tan(delta_max)
    if radius1 + 1e-12 < minimum_allowed_radius:
        raise ValueError(
            "Rmin1 is too small for delta_max_deg; minimum radius is "
            f"{minimum_allowed_radius:.4f} m"
        )
    if radius2 + 1e-12 < minimum_allowed_radius:
        raise ValueError(
            "Rmin2 is too small for delta_max_deg; minimum radius is "
            f"{minimum_allowed_radius:.4f} m"
        )

    s_values = [0.0]
    k_values = [0.0]

    # Straight lead-in. It guarantees zero steering at the beginning.
    _append_piece(
        s_values,
        k_values,
        d0,
        ds,
        lambda local_s: np.zeros_like(local_s),
    )

    _append_clothoid_sequence(
        s_values, k_values, radius1, clothoid1, arc1, sign1, ds
    )
    _append_clothoid_sequence(
        s_values, k_values, radius2, clothoid2, arc2, sign2, ds
    )

    s = np.asarray(s_values, dtype=float)
    kappa = np.asarray(k_values, dtype=float)
    if len(s) < 3 or np.any(np.diff(s) <= 0.0):
        raise ValueError("Generated path sampling is invalid")

    # Integrate the reverse bicycle-model path using midpoint integration.
    # s increases along the actual reverse displacement, opposite to body yaw.
    theta = np.empty_like(s)
    x = np.empty_like(s)
    y = np.empty_like(s)
    theta[0] = float(p["theta0"])
    x[0] = float(p["x0"])
    y[0] = float(p["y0"])

    for i, step in enumerate(np.diff(s)):
        dtheta = 0.5 * (kappa[i] + kappa[i + 1]) * step
        theta[i + 1] = theta[i] + dtheta
        theta_mid = theta[i] + 0.5 * dtheta
        x[i + 1] = x[i] - step * math.cos(theta_mid)
        y[i + 1] = y[i] - step * math.sin(theta_mid)

    # Reverse Ackermann kinematics: v < 0 and yaw_dot = v/L * tan(delta).
    # Therefore d(yaw)/ds = -tan(delta)/L = kappa.
    delta = -np.arctan(wheelbase * kappa)
    max_delta_deg = math.degrees(float(np.max(np.abs(delta))))
    if max_delta_deg > delta_max_deg + 1e-7:
        raise ValueError("Generated path exceeds delta_max_deg")

    # Signed profile: negative means reverse. The launch parameter remains a
    # positive magnitude so callers do not need to type a negative value.
    speed_profile = np.full_like(s, -constant_speed, dtype=float)
    delta_ds = np.gradient(delta, s)

    return {
        "s": s,
        "x": x,
        "y": y,
        "theta": theta,
        "kappa": kappa,
        "delta": delta,
        "delta_ds": delta_ds,
        "v": speed_profile,
        "length": float(s[-1]),
        "Rmin_allowed": float(minimum_allowed_radius),
        "max_delta_deg": float(max_delta_deg),
        "constant_speed_mps": constant_speed,
    }


def wrap_angle(angle: float) -> float:
    """Normalize an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def transform_plan_to_pose(plan: Dict[str, np.ndarray | float], pose):
    """Place the planned start at the current pose; theta is body yaw."""
    px, py, yaw = (float(value) for value in pose)
    x = plan["x"]
    y = plan["y"]
    theta = plan["theta"]

    yaw_offset = wrap_angle(yaw - float(theta[0]))
    cosine = math.cos(yaw_offset)
    sine = math.sin(yaw_offset)

    dx = x - float(x[0])
    dy = y - float(y[0])
    x_world = px + cosine * dx - sine * dy
    y_world = py + sine * dx + cosine * dy
    theta_world = np.asarray(
        [wrap_angle(float(value) + yaw_offset) for value in theta],
        dtype=float,
    )
    return x_world, y_world, theta_world


def project_pose_to_path(
    x: float,
    y: float,
    path_x: np.ndarray,
    path_y: np.ndarray,
    path_s: np.ndarray,
    last_segment: int,
    search_back: int = 4,
    search_ahead: int = 80,
):
    """Project onto a local path window; reverse travel progress raises s."""
    n = len(path_s)
    if n < 2:
        raise ValueError("Path needs at least two points")

    lo = max(0, int(last_segment) - int(search_back))
    hi = min(n - 2, int(last_segment) + int(search_ahead))
    best = None

    for i in range(lo, hi + 1):
        ax = float(path_x[i])
        ay = float(path_y[i])
        bx = float(path_x[i + 1])
        by = float(path_y[i + 1])
        vx = bx - ax
        vy = by - ay
        denominator = vx * vx + vy * vy
        if denominator <= 1e-16:
            continue

        t = ((x - ax) * vx + (y - ay) * vy) / denominator
        t = min(1.0, max(0.0, t))
        qx = ax + t * vx
        qy = ay + t * vy
        error = math.hypot(x - qx, y - qy)
        projected_s = float(path_s[i] + t * (path_s[i + 1] - path_s[i]))

        if best is None or error < best[0]:
            best = (error, projected_s, i)

    if best is None:
        raise ValueError("Could not project odometry onto path")

    return best[1], best[0], best[2]
