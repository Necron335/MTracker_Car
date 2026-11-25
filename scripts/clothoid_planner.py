#!/usr/bin/env python3
"""Geometry and feed-forward profiles for the MTracker reverse-clothoid demo.

The path is parameterized in the actual reverse-driving order: current robot
pose -> parking target. Vehicle yaw is the body heading; displacement is
opposite to that heading because speed is negative. All lengths are metres,
speeds m/s, steering angles radians.
"""

from __future__ import annotations

import math
from typing import Dict, Iterable

import numpy as np


def _append_piece(s_values, k_values, length: float, ds: float, curvature_fn) -> None:
    """Append one curvature-defined piece, omitting its duplicate first sample."""
    if length <= 1e-12:
        return
    count = max(1, int(math.ceil(length / ds)))
    local_s = np.linspace(0.0, length, count + 1)
    local_k = np.asarray(curvature_fn(local_s), dtype=float)
    s0 = float(s_values[-1])
    s_values.extend((s0 + local_s[1:]).tolist())
    k_values.extend(local_k[1:].tolist())


def _append_clothoid_sequence(s_values, k_values, radius, clothoid_length,
                              arc_length, turn_sign, ds) -> None:
    """Append ramp-up clothoid, circular arc and ramp-down clothoid."""
    scale = float(turn_sign) / (float(radius) * float(clothoid_length))
    _append_piece(
        s_values, k_values, clothoid_length, ds,
        lambda u: scale * u,
    )
    _append_piece(
        s_values, k_values, arc_length, ds,
        lambda u: np.full_like(u, float(turn_sign) / float(radius)),
    )
    _append_piece(
        s_values, k_values, clothoid_length, ds,
        lambda u: scale * (float(clothoid_length) - u),
    )


def _speed_profile_from_paper(s: np.ndarray, p: Dict[str, float]) -> np.ndarray:
    """Translate the user's MATLAB Eq. (5), using the paper's reverse sign.

    The source paper's printed third branch can exceed Vclothoid for some
    Delta_d values. The MATLAB file defaults to a constant -Vclothoid plateau;
    this implementation retains that behavior.
    """
    d0 = p["d0"]
    lmin1, lmin2 = p["Lmin1"], p["Lmin2"]
    larc1, larc2 = p["Larc1"], p["Larc2"]
    vmax, vcl = p["Vmax"], p["Vclothoid"]
    a_abs = abs(p["ac"])
    lseq1 = 2.0 * lmin1 + larc1
    lseq2 = 2.0 * lmin2 + larc2
    ltotal = d0 + lseq1 + lseq2

    lm = vmax * vmax / (2.0 * a_abs)
    lp = vcl * vcl / (2.0 * a_abs)
    ld = (vmax * vmax - vcl * vcl) / (2.0 * a_abs)
    d1 = d0 + lmin1 + larc1 / 2.0
    d2 = d0 + lseq1 + lmin2
    d3 = ltotal - lmin2 - larc2 / 2.0
    slow_end = ltotal - lp

    result = np.zeros_like(s, dtype=float)
    for i, di_value in enumerate(s):
        di = float(di_value)
        if di <= d0 - ld:
            result[i] = -min(vmax, math.sqrt(max(0.0, 2.0 * a_abs * di)))
        elif di <= d0:
            delta_d = max(di - (d0 - ld), 0.0)
            result[i] = -math.sqrt(max(0.0, vmax * vmax - 2.0 * a_abs * delta_d))
        elif di <= d0 + lmin1:
            result[i] = -vcl
        elif di <= d1:
            delta_d = max(di - (d0 + lmin1), 0.0)
            result[i] = -min(vmax, math.sqrt(vcl * vcl + 2.0 * a_abs * delta_d))
        elif di <= d2:
            delta_d = max(di - d1, 0.0)
            result[i] = -min(vcl, math.sqrt(max(0.0, vmax * vmax - 2.0 * a_abs * delta_d)))
        elif di <= d3:
            delta_d = max(di - d2, 0.0)
            result[i] = -min(vmax, math.sqrt(vcl * vcl + 2.0 * a_abs * delta_d))
        elif di <= slow_end:
            delta_d = max(di - d3, 0.0)
            result[i] = -min(vcl, math.sqrt(max(0.0, vmax * vmax - 2.0 * a_abs * delta_d)))
        else:
            delta_d = max(di - slow_end, 0.0)
            result[i] = -math.sqrt(max(0.0, vcl * vcl - 2.0 * a_abs * delta_d))
    return result


def build_plan(p: Dict[str, float]) -> Dict[str, np.ndarray | float]:
    """Build the two-sequence clothoid plan and control profiles.

    Path coordinates are generated in the direction of physical reverse
    travel. The vehicle starts at s=0 and progresses to s=Ltotal while the
    signed longitudinal velocity is negative.
    """
    required = (
        "wheelbase", "delta_max_deg", "d0", "Rmin1", "Lmin1", "Larc1",
        "turnSign1", "Rmin2", "Lmin2", "Larc2", "turnSign2", "ds",
        "x0", "y0", "theta0", "Vmax", "Vclothoid", "ac",
        "max_steering_rate_deg_s",
    )
    missing = [name for name in required if name not in p]
    if missing:
        raise ValueError("Missing planner parameters: " + ", ".join(missing))

    wheelbase = float(p["wheelbase"])
    delta_max = math.radians(float(p["delta_max_deg"]))
    d0, ds = float(p["d0"]), float(p["ds"])
    r1, r2 = float(p["Rmin1"]), float(p["Rmin2"])
    lm1, lm2 = float(p["Lmin1"]), float(p["Lmin2"])
    la1, la2 = float(p["Larc1"]), float(p["Larc2"])
    sign1, sign2 = int(p["turnSign1"]), int(p["turnSign2"])
    vmax, vcl, accel = float(p["Vmax"]), float(p["Vclothoid"]), abs(float(p["ac"]))

    if wheelbase <= 0.0 or ds <= 0.0:
        raise ValueError("wheelbase and ds must be positive")
    if d0 < 0.0 or r1 <= 0.0 or r2 <= 0.0 or lm1 <= 0.0 or lm2 <= 0.0:
        raise ValueError("d0 must be nonnegative; radii and clothoid lengths must be positive")
    if la1 < 0.0 or la2 < 0.0:
        raise ValueError("Circular-arc lengths must be nonnegative")
    if sign1 not in (-1, 1) or sign2 not in (-1, 1):
        raise ValueError("turnSign1 and turnSign2 must be -1 or +1")
    if not (0.0 < vcl < vmax) or accel <= 0.0:
        raise ValueError("Require Vmax > Vclothoid > 0 and ac > 0")

    r_allowed = wheelbase / math.tan(delta_max)
    if r1 + 1e-12 < r_allowed or r2 + 1e-12 < r_allowed:
        raise ValueError(
            f"Steering limit exceeded: both radii must be >= {r_allowed:.4f} m"
        )

    lseq1 = 2.0 * lm1 + la1
    lseq2 = 2.0 * lm2 + la2
    ltotal = d0 + lseq1 + lseq2
    lm = vmax * vmax / (2.0 * accel)
    lp = vcl * vcl / (2.0 * accel)
    ld = (vmax * vmax - vcl * vcl) / (2.0 * accel)

    # A nonzero straight d0 is needed by Eq. (5) to provide a continuous
    # acceleration/deceleration ramp from/to rest. d0=0 in the uploaded
    # MATLAB file would produce an instantaneous 0 -> Vclothoid jump.
    if d0 + 1e-10 < lm + ld:
        raise ValueError(
            f"Eq. (5) needs d0 >= Lm + Ld = {lm + ld:.4f} m; "
            f"received d0={d0:.4f} m. Increase d0 or lower Vmax/ac."
        )
    if la1 / 2.0 + 1e-10 < ld or la2 / 2.0 + 1e-10 < ld:
        raise ValueError(f"Each half circular arc must be >= Ld = {ld:.4f} m")
    d1 = d0 + lm1 + la1 / 2.0
    d2 = d0 + lseq1 + lm2
    d3 = ltotal - lm2 - la2 / 2.0
    slow_end = ltotal - lp
    if d2 - d1 + 1e-10 < ld:
        raise ValueError("The segment [d1,d2] is too short for the Eq. (5) speed ramp")
    if slow_end - d3 + 1e-10 < ld:
        raise ValueError("The segment [d3,Ltotal-Lp] is too short for the Eq. (5) speed ramp")

    s_values = [0.0]
    k_values = [0.0]
    _append_piece(s_values, k_values, d0, ds, lambda u: np.zeros_like(u))
    _append_clothoid_sequence(s_values, k_values, r1, lm1, la1, sign1, ds)
    _append_clothoid_sequence(s_values, k_values, r2, lm2, la2, sign2, ds)

    s = np.asarray(s_values, dtype=float)
    kappa = np.asarray(k_values, dtype=float)
    if len(s) < 3 or np.any(np.diff(s) <= 0.0):
        raise ValueError("Generated path sampling is invalid")

    # Integrate the bicycle-path geometry using midpoint integration.
    # Curvature is linear on clothoids and constant on circular arcs.
    theta = np.empty_like(s)
    x = np.empty_like(s)
    y = np.empty_like(s)
    theta[0] = float(p["theta0"])
    x[0], y[0] = float(p["x0"]), float(p["y0"])
    for i, step in enumerate(np.diff(s)):
        dtheta = 0.5 * (kappa[i] + kappa[i + 1]) * step
        theta[i + 1] = theta[i] + dtheta
        theta_mid = theta[i] + 0.5 * dtheta
        # Reverse motion: the car translates opposite to its body heading.
        x[i + 1] = x[i] - step * math.cos(theta_mid)
        y[i + 1] = y[i] - step * math.sin(theta_mid)

    # From theta_dot = (v / wheelbase) * tan(delta), with v < 0.
    delta = -np.arctan(wheelbase * kappa)
    max_delta_deg = math.degrees(float(np.max(np.abs(delta))))
    if max_delta_deg > float(p["delta_max_deg"]) + 1e-7:
        raise ValueError("Generated path exceeds delta_max_deg")

    v_profile = _speed_profile_from_paper(s, p)
    if abs(float(v_profile[0])) > 1e-7 or abs(float(v_profile[-1])) > 1e-7:
        raise ValueError("Speed profile must start and end at zero; review d0 and Eq. (5) parameters")

    delta_ds = np.gradient(delta, s)
    return {
        "s": s,
        "x": x,
        "y": y,
        "theta": theta,
        "kappa": kappa,
        "delta": delta,
        "delta_ds": delta_ds,
        "v": v_profile,
        "length": float(s[-1]),
        "Rmin_allowed": float(r_allowed),
        "Lm": float(lm),
        "Lp": float(lp),
        "Ld": float(ld),
        "d1": float(d1),
        "d2": float(d2),
        "d3": float(d3),
        "slow_end": float(slow_end),
        "max_delta_deg": float(max_delta_deg),
    }


def wrap_angle(angle: float) -> float:
    """Normalize an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def transform_plan_to_pose(plan: Dict[str, np.ndarray | float], pose):
    """Place plan start at current odometry pose and align start body yaw."""
    px, py, yaw = (float(v) for v in pose)
    x, y, theta = plan["x"], plan["y"], plan["theta"]
    yaw_offset = wrap_angle(yaw - float(theta[0]))
    c, s = math.cos(yaw_offset), math.sin(yaw_offset)
    dx = x - float(x[0])
    dy = y - float(y[0])
    x_world = px + c * dx - s * dy
    y_world = py + s * dx + c * dy
    theta_world = np.asarray([wrap_angle(float(v) + yaw_offset) for v in theta])
    return x_world, y_world, theta_world


def project_pose_to_path(x: float, y: float, path_x: np.ndarray,
                         path_y: np.ndarray, path_s: np.ndarray,
                         last_segment: int, search_back: int = 80,
                         search_ahead: int = 4):
    """Project odometry onto a local path window; reverse progress raises s."""
    n = len(path_s)
    if n < 2:
        raise ValueError("Path needs at least two points")
    lo = max(0, int(last_segment) - int(search_back))
    hi = min(n - 2, int(last_segment) + int(search_ahead))
    best = None
    for i in range(lo, hi + 1):
        ax, ay = float(path_x[i]), float(path_y[i])
        bx, by = float(path_x[i + 1]), float(path_y[i + 1])
        vx, vy = bx - ax, by - ay
        denom = vx * vx + vy * vy
        if denom <= 1e-16:
            continue
        t = ((x - ax) * vx + (y - ay) * vy) / denom
        t = min(1.0, max(0.0, t))
        qx, qy = ax + t * vx, ay + t * vy
        err = math.hypot(x - qx, y - qy)
        s_proj = float(path_s[i] + t * (path_s[i + 1] - path_s[i]))
        if best is None or err < best[0]:
            best = (err, s_proj, i)
    if best is None:
        raise ValueError("Could not project odometry onto path")
    return best[1], best[0], best[2]
