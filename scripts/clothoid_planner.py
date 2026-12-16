#!/usr/bin/env python3
"""Generate a reverse-driving double-clothoid path from its endpoints.

The geometric construction follows the supplied MATLAB implementation:

    clothoid -> circular arc -> clothoid ->
    clothoid -> circular arc -> clothoid

The parameters Rmin, Lmin and Larc are solved from (x0, y0), (xf, yf),
initial path tangent theta0 and arcRatio.  They are no longer entered manually.

Coordinate convention
---------------------
The endpoint coordinates and theta0 use the MATLAB path-reference frame:
+X points along the direction in which the geometric path is parameterized.
The vehicle itself drives in reverse, so its body yaw is the path tangent + pi.
At runtime transform_plan_to_pose() aligns this template with measured odometry.
The target (xf, yf) is therefore relative to the template start, not an absolute
map/odom coordinate.

All lengths are metres, speed is m/s and angles are radians unless a parameter
name explicitly says degrees.
"""

from __future__ import annotations

import math
from typing import Dict

import numpy as np


def _fresnel_cs_numeric(u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Numerically evaluate MATLAB's Fresnel C(u), S(u) integrals.

    This mirrors the MATLAB helper that samples the integrands on a dense
    uniform grid and integrates them with the trapezoidal rule.  np.interp is
    used instead of MATLAB's pchip; with the same dense grid the difference is
    negligible relative to the trajectory sampling distance.
    """
    values = np.asarray(u, dtype=float)
    original_shape = values.shape
    if values.size == 0:
        return np.zeros(original_shape), np.zeros(original_shape)
    if np.any(~np.isfinite(values)) or np.any(values < 0.0):
        raise ValueError("Fresnel arguments must be finite and nonnegative")

    u_max = float(np.max(values))
    if u_max <= 0.0:
        return np.zeros(original_shape), np.zeros(original_shape)

    n_grid = max(10001, int(math.ceil(20000.0 * u_max)) + 1)
    grid = np.linspace(0.0, u_max, n_grid)
    phase = 0.5 * math.pi * grid * grid
    delta = np.diff(grid)

    c_grid = np.empty(n_grid, dtype=float)
    s_grid = np.empty(n_grid, dtype=float)
    c_grid[0] = 0.0
    s_grid[0] = 0.0
    c_grid[1:] = np.cumsum(
        0.5 * (np.cos(phase[:-1]) + np.cos(phase[1:])) * delta
    )
    s_grid[1:] = np.cumsum(
        0.5 * (np.sin(phase[:-1]) + np.sin(phase[1:])) * delta
    )

    c_values = np.interp(values.ravel(), grid, c_grid).reshape(original_shape)
    s_values = np.interp(values.ravel(), grid, s_grid).reshape(original_shape)
    return c_values, s_values


def _clothoid_sequence(
    x_start: float,
    y_start: float,
    theta_start: float,
    radius: float,
    clothoid_length: float,
    arc_length: float,
    turn_sign: int,
    ds: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Generate one clothoid/arc/clothoid sequence using MATLAB equations.

    Curvature changes 0 -> turn_sign/radius -> 0.  theta_start and the
    returned theta are path-tangent angles, not vehicle body yaw angles.
    """
    if not math.isfinite(radius) or radius <= 0.0:
        raise ValueError("radius must be finite and positive for a clothoid sequence")
    if not math.isfinite(clothoid_length) or clothoid_length <= 0.0:
        raise ValueError("clothoid_length must be finite and positive")
    if not math.isfinite(arc_length) or arc_length < 0.0:
        raise ValueError("arc_length must be finite and nonnegative")
    if turn_sign not in (-1, 1):
        raise ValueError("turn_sign must be -1 or +1")
    if not math.isfinite(ds) or ds <= 0.0:
        raise ValueError("ds must be finite and positive")

    a_min = math.sqrt(radius * clothoid_length)
    scale = a_min * math.sqrt(math.pi)

    # First clothoid: curvature 0 -> turn_sign/radius.
    n1 = max(2, int(math.ceil(clothoid_length / ds)))
    s1 = np.linspace(0.0, clothoid_length, n1 + 1)
    c1, f1 = _fresnel_cs_numeric(s1 / scale)
    p1 = scale * (c1 + 1j * float(turn_sign) * f1)
    theta1 = float(turn_sign) * s1**2 / (2.0 * a_min**2)
    kappa1 = float(turn_sign) * s1 / (radius * clothoid_length)

    # Circular arc: constant curvature turn_sign/radius.
    if arc_length > 0.0:
        n_arc = max(2, int(math.ceil(arc_length / ds)))
        s_arc = np.linspace(0.0, arc_length, n_arc + 1)
    else:
        s_arc = np.array([0.0], dtype=float)
    phi_arc = s_arc / radius
    p_arc_local = radius * np.sin(phi_arc) + (
        1j * float(turn_sign) * radius * (1.0 - np.cos(phi_arc))
    )
    p2 = p1[-1] + np.exp(1j * theta1[-1]) * p_arc_local
    theta2 = theta1[-1] + float(turn_sign) * phi_arc
    kappa_arc = float(turn_sign) / radius * np.ones_like(s_arc)

    # Second clothoid: curvature turn_sign/radius -> 0.
    n3 = max(2, int(math.ceil(clothoid_length / ds)))
    s3 = np.linspace(0.0, clothoid_length, n3 + 1)
    s_back = clothoid_length - s3
    c_back, f_back = _fresnel_cs_numeric(s_back / scale)
    p_back = scale * (c_back + 1j * float(turn_sign) * f_back)
    total_rotation_before_exit = (
        2.0 * theta1[-1] + float(turn_sign) * arc_length / radius
    )
    p_exit = np.exp(1j * total_rotation_before_exit) * np.conj(p1[-1] - p_back)
    p3 = p2[-1] + p_exit
    theta3 = (
        float(turn_sign) * (clothoid_length / radius + arc_length / radius)
        - float(turn_sign) * s_back**2 / (2.0 * a_min**2)
    )
    kappa3 = float(turn_sign) * s_back / (radius * clothoid_length)

    # Join segments without repeating boundary samples.
    p_local = np.concatenate((p1, p2[1:], p3[1:]))
    theta_local = np.concatenate((theta1, theta2[1:], theta3[1:]))
    kappa_local = np.concatenate((kappa1, kappa_arc[1:], kappa3[1:]))
    s_local = np.concatenate(
        (s1, clothoid_length + s_arc[1:], clothoid_length + arc_length + s3[1:])
    )

    p_global = (complex(x_start, y_start) + np.exp(1j * theta_start) * p_local)
    return (
        p_global.real,
        p_global.imag,
        theta_start + theta_local,
        kappa_local,
        s_local,
    )


def calculate_double_clothoid_params(
    start_point: tuple[float, float],
    end_point: tuple[float, float],
    theta0: float,
    arc_ratio: float,
) -> Dict[str, float | int]:
    """Solve the symmetric double-clothoid parameters from two endpoints.

    This is the Python equivalent of MATLAB's
    calculateDoubleClothoidParams().  It uses a normalized sequence
    (Lmin=1, Larc=arc_ratio) to obtain the scale, then scales Rmin, Lmin and
    Larc so that the generated endpoint coincides with end_point.
    """
    if len(start_point) != 2 or len(end_point) != 2:
        raise ValueError("start_point and end_point must be [x, y] pairs")
    values = (*start_point, *end_point, theta0, arc_ratio)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("Endpoint coordinates, theta0 and arc_ratio must be finite")
    if arc_ratio <= 0.0:
        raise ValueError("arcRatio must be positive")

    x0, y0 = (float(value) for value in start_point)
    xf, yf = (float(value) for value in end_point)
    dx = xf - x0
    dy = yf - y0

    # Endpoint vector in the local frame whose +X axis is theta0.
    x_local = math.cos(theta0) * dx + math.sin(theta0) * dy
    y_local = -math.sin(theta0) * dx + math.cos(theta0) * dy
    distance = math.hypot(x_local, y_local)
    if distance <= 1e-9:
        raise ValueError("Start and end points must be different")
    if x_local <= 0.0:
        raise ValueError(
            "The endpoint must lie in front of the start along the MATLAB "
            "path-tangent direction theta0 (x_local must be > 0)."
        )

    alpha_local = math.atan2(y_local, x_local)
    max_endpoint_angle = math.radians(45.0)
    if abs(alpha_local) > max_endpoint_angle + 1e-10:
        raise ValueError(
            "The endpoint angle relative to theta0 is "
            f"{math.degrees(alpha_local):.2f} deg; this symmetric construction "
            "supports only +/-45 deg. Change theta0 or choose another path family."
        )

# Preserve the endpoint-side convention used by the proven main
    # branch generator. The path is transformed/reversed when placed at the
    # correction point; do not invert this template sign here.
    turn_sign1 = 1 if y_local >= 0.0 else -1
    turn_sign2 = -turn_sign1

    # Same straight-line special case as the MATLAB script.
    if abs(alpha_local) < 1e-10:
        return {
            "Rmin": math.inf,
            "Lmin": distance / (2.0 * (2.0 + arc_ratio)),
            "Larc": arc_ratio * distance / (2.0 * (2.0 + arc_ratio)),
            "turnSign1": turn_sign1,
            "turnSign2": turn_sign2,
            "alphaLocal": alpha_local,
            "distance": distance,
            "xLocal": x_local,
            "yLocal": y_local,
        }

    # q = Lmin/Rmin, derived from the endpoint bearing.
    q = 2.0 * abs(alpha_local) / (1.0 + arc_ratio)
    radius_normalized = 1.0 / q
    ds_normalized = 0.005  # same normalized sampling step as MATLAB

    xn1, yn1, theta1, _, _ = _clothoid_sequence(
        0.0, 0.0, 0.0, radius_normalized, 1.0, arc_ratio,
        turn_sign1, ds_normalized,
    )
    xn2, yn2, _, _, _ = _clothoid_sequence(
        float(xn1[-1]), float(yn1[-1]), float(theta1[-1]),
        radius_normalized, 1.0, arc_ratio, turn_sign2, ds_normalized,
    )

    normalized_length = math.hypot(float(xn2[-1]), float(yn2[-1]))
    if not math.isfinite(normalized_length) or normalized_length <= 1e-12:
        raise ValueError("Could not calculate the normalized double-clothoid geometry")

    scale = distance / normalized_length
    l_min = scale
    l_arc = arc_ratio * l_min
    r_min = scale / q

    return {
        "Rmin": r_min,
        "Lmin": l_min,
        "Larc": l_arc,
        "turnSign1": turn_sign1,
        "turnSign2": turn_sign2,
        "alphaLocal": alpha_local,
        "distance": distance,
        "xLocal": x_local,
        "yLocal": y_local,
    }


def wrap_angle(angle: float) -> float:
    """Normalize an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def build_plan(
    p: Dict[str, float],
    enforce_vehicle_limits: bool = True,
) -> Dict[str, np.ndarray | float | int]:
    """Build the reverse path and steering/speed profiles from endpoint data.

    Set enforce_vehicle_limits=False only for offline diagnostics. It allows
    construction of a mathematically valid candidate even when its curvature
    exceeds the physical steering limit; such a candidate must never be sent
    to the motion controller.


    Required inputs: wheelbase, delta_max_deg, ds, x0, y0, xf, yf, theta0,
    arcRatio and constant_speed_mps.  Rmin/Lmin/Larc/turn signs are calculated
    automatically and must not be supplied by the caller.
    """
    required = (
        "wheelbase", "delta_max_deg", "ds", "x0", "y0", "xf", "yf",
        "theta0", "arcRatio", "constant_speed_mps",
    )
    missing = [name for name in required if name not in p]
    if missing:
        raise ValueError("Missing planner parameters: " + ", ".join(missing))
    for name in required:
        if not math.isfinite(float(p[name])):
            raise ValueError(f"Planner parameter {name} must be finite")

    wheelbase = float(p["wheelbase"])
    delta_max_deg = float(p["delta_max_deg"])
    ds = float(p["ds"])
    theta0_path = float(p["theta0"])
    constant_speed = float(p["constant_speed_mps"])
    if wheelbase <= 0.0:
        raise ValueError("wheelbase must be positive")
    if not 0.0 < delta_max_deg < 45.0:
        raise ValueError("delta_max_deg must be between 0 and 45 degrees")
    if ds <= 0.0:
        raise ValueError("ds must be positive")
    if constant_speed <= 0.0:
        raise ValueError("constant_speed_mps must be a positive speed magnitude")

    start_point = (float(p["x0"]), float(p["y0"]))
    end_point = (float(p["xf"]), float(p["yf"]))
    geometry = calculate_double_clothoid_params(
        start_point, end_point, theta0_path, float(p["arcRatio"])
    )
    r_min = float(geometry["Rmin"])
    l_min = float(geometry["Lmin"])
    l_arc = float(geometry["Larc"])
    turn_sign1 = int(geometry["turnSign1"])
    turn_sign2 = int(geometry["turnSign2"])

    delta_max = math.radians(delta_max_deg)
    minimum_allowed_radius = wheelbase / math.tan(delta_max)
    if (
        enforce_vehicle_limits
        and math.isfinite(r_min)
        and r_min + 1e-12 < minimum_allowed_radius
    ):
        raise ValueError(
            f"The calculated Rmin={r_min:.4f} m is below the vehicle limit "
            f"Rmin_allowed={minimum_allowed_radius:.4f} m. Move the endpoint, "
            "change the path geometry; do not exceed the hardware steering limit."
        )

    if math.isinf(r_min):
        # Straight-line case, exactly as in the MATLAB top-level script.
        distance = float(geometry["distance"])
        count = max(2, int(math.ceil(distance / ds)))
        s = np.linspace(0.0, distance, count + 1)
        x = start_point[0] + s * math.cos(theta0_path)
        y = start_point[1] + s * math.sin(theta0_path)
        theta_path = np.full_like(s, theta0_path)
        kappa = np.zeros_like(s)
        l_seq1 = distance / 2.0
        l_seq2 = distance / 2.0
    else:
        # First clothoid-arc-clothoid sequence.
        x1, y1, theta1, kappa1, s1 = _clothoid_sequence(
            start_point[0], start_point[1], theta0_path,
            r_min, l_min, l_arc, turn_sign1, ds,
        )
        l_seq1 = 2.0 * l_min + l_arc

        # Second, mirrored sequence: same parameters and opposite turn sign.
        x2, y2, theta2, kappa2, s2 = _clothoid_sequence(
            float(x1[-1]), float(y1[-1]), float(theta1[-1]),
            r_min, l_min, l_arc, turn_sign2, ds,
        )
        x = np.concatenate((x1, x2[1:]))
        y = np.concatenate((y1, y2[1:]))
        theta_path = np.concatenate((theta1, theta2[1:]))
        kappa = np.concatenate((kappa1, kappa2[1:]))
        s = np.concatenate((s1, l_seq1 + s2[1:]))
        l_seq2 = 2.0 * l_min + l_arc

    if len(s) < 3 or np.any(np.diff(s) <= 0.0):
        raise ValueError("Generated path sampling is invalid")

    endpoint_error = math.hypot(float(x[-1]) - end_point[0], float(y[-1]) - end_point[1])
    endpoint_tolerance = max(1e-4, 1e-4 * float(geometry["distance"]))
    if endpoint_error > endpoint_tolerance:
        raise ValueError(
            f"Generated path does not reach the requested endpoint: "
            f"error={endpoint_error:.6f} m, tolerance={endpoint_tolerance:.6f} m"
        )

    # theta_path is the direction of increasing path s.  Since the car drives
    # backwards, body yaw is opposite to the path tangent.  Use +pi (rather
    # than -pi) to keep a continuous, unwrapped local angle around +pi.
    theta_body = theta_path + math.pi

    # Reverse Ackermann kinematics: d(yaw_body)/ds = kappa and v < 0,
    # hence the physical virtual-front-wheel angle is -atan(wheelbase*kappa).
    delta = -np.arctan(wheelbase * kappa)
    max_delta_deg = math.degrees(float(np.max(np.abs(delta))))
    if enforce_vehicle_limits and max_delta_deg > delta_max_deg + 1e-7:
        raise ValueError("Generated path exceeds delta_max_deg")

    speed_profile = np.full_like(s, -constant_speed, dtype=float)
    delta_ds = np.gradient(delta, s)
    return {
        "s": s,
        "x": x,
        "y": y,
        "theta": theta_body,
        "theta_path": theta_path,
        "kappa": kappa,
        "delta": delta,
        "delta_ds": delta_ds,
        "v": speed_profile,
        "length": float(s[-1]),
        "Rmin_allowed": float(minimum_allowed_radius),
        "max_delta_deg": float(max_delta_deg),
        "constant_speed_mps": constant_speed,
        "Rmin": r_min,
        "Lmin": l_min,
        "Larc": l_arc,
        "turnSign1": turn_sign1,
        "turnSign2": turn_sign2,
        "alphaLocal": float(geometry["alphaLocal"]),
        "endpoint_error": endpoint_error,
        "end_x": float(x[-1]),
        "end_y": float(y[-1]),
        "sequence1_length": float(l_seq1),
        "sequence2_length": float(l_seq2),
    }


def transform_plan_to_pose(plan: Dict[str, np.ndarray | float], pose):
    """Place the template start at measured odometry pose.

    The plan's theta array stores BODY yaw.  Angles are kept unwrapped after
    transformation so interpolation in the tracker does not cross a +/-pi
    discontinuity inside a continuous path.
    """
    px, py, yaw = (float(value) for value in pose)
    x = np.asarray(plan["x"], dtype=float)
    y = np.asarray(plan["y"], dtype=float)
    theta = np.asarray(plan["theta"], dtype=float)
    if x.size == 0 or y.size != x.size or theta.size != x.size:
        raise ValueError("Plan x/y/theta arrays must be nonempty and have equal lengths")

    yaw_offset = wrap_angle(yaw - float(theta[0]))
    cosine = math.cos(yaw_offset)
    sine = math.sin(yaw_offset)
    dx = x - float(x[0])
    dy = y - float(y[0])
    x_world = px + cosine * dx - sine * dy
    y_world = py + sine * dx + cosine * dy
    theta_world = theta + yaw_offset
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
    """Project a measured pose onto a local path window."""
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


def compute_correction_point(
    initial_x: float,
    initial_y: float,
    initial_yaw: float,
    wheelbase: float,
    delta_max_deg: float,
    clothoid_speed_mps: float,
    max_steering_rate_deg_s: float,
) -> Dict[str, float]:
    """Compute the correction point using equations (22)-(26) of the paper.

    Coordinates are expressed in a goal-centred frame whose +X axis is the
    final vehicle heading. initial_x and initial_y are the initial rear-axle
    coordinates in that frame. initial_yaw is the initial heading relative
    to the final heading.

    The root of equation (25) is searched on the physically relevant x >= 0
    branch. The paper's example uses this branch (e.g. (8.2, 4.0) m).
    """
    values = (
        initial_x, initial_y, initial_yaw, wheelbase, delta_max_deg,
        clothoid_speed_mps, max_steering_rate_deg_s,
    )
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("Correction-point inputs must be finite")
    if wheelbase <= 0.0:
        raise ValueError("wheelbase must be positive")
    if not 0.0 < delta_max_deg < 45.0:
        raise ValueError("delta_max_deg must be between 0 and 45 degrees")
    if clothoid_speed_mps <= 0.0:
        raise ValueError("clothoid_speed_mps must be positive")
    if max_steering_rate_deg_s <= 0.0:
        raise ValueError("max_steering_rate_deg_s must be positive")

    # Equation (2), using the exact bicycle-model relation tan(delta).
    delta_max = math.radians(float(delta_max_deg))
    steering_rate = math.radians(float(max_steering_rate_deg_s))
    r_min = float(wheelbase) / math.tan(delta_max)

    # Section II: Lmin = Vlongi * tmin, tmin = delta_max / steering_rate.
    l_min = float(clothoid_speed_mps) * delta_max / steering_rate
    a_min = math.sqrt(r_min * l_min)

    # Equation (22): point qr on the clothoid at travelled distance Lmin.
    fresnel_u = a_min / (r_min * math.sqrt(math.pi))
    fresnel_c, fresnel_s = _fresnel_cs_numeric(np.asarray([fresnel_u]))
    x_r = a_min * math.sqrt(math.pi) * float(fresnel_c[0])
    y_r = a_min * math.sqrt(math.pi) * float(fresnel_s[0])
    theta_r = (a_min * a_min) / (2.0 * r_min * r_min)

    # Reflect the construction for a parking slot on the other side.
    side = 1.0 if float(initial_y) >= 0.0 else -1.0
    y_init = abs(float(initial_y))
    theta_init = side * float(initial_yaw)

    # Construct the centre of the minimum-radius circle from the tangent
    # direction at qr. The y expression is R*cos(theta_r), the perpendicular
    # offset of a circle centre. The paper's printed Eq. (23) shows sin here;
    # that does not form the expected circle centre for small theta_r.
    x_cl = x_r - r_min * math.sin(theta_r)
    y_cl = y_r + r_min * math.cos(theta_r)
    r1 = math.hypot(x_cl, y_cl)
    if r1 <= 1e-12:
        raise ValueError("Correction-point construction produced a zero R1 radius")
    # Equation (24): mu = atan(xcl / ycl), expressed robustly by atan2.
    mu = math.atan2(x_cl, y_cl)

    # Equations (25)-(26). Ecorrect lies on the straight line through the
    # initial pose with heading theta_init.
    def residual(x_correct: float) -> float:
        y_correct = y_init - (
            float(initial_x) - x_correct
        ) * math.tan(theta_init)
        d_ce = math.hypot(x_cl - x_correct, y_cl - y_correct)
        if d_ce <= 1e-12:
            return float("nan")
        cosine_argument = (y_correct - y_cl) / d_ce
        cosine_argument = max(-1.0, min(1.0, cosine_argument))
        # Equation (26): alpha = acos((yEcorrect-yCl)/dCE)
        #                    - mu + theta_Einit.
        # With the geometric centre offset below (R*cos(theta_r)), this
        # reproduces the paper's numerical example (about 8.2, 4.0 m).
        alpha = math.acos(cosine_argument) - mu + theta_init
        return (
            3.0 * r1 * r1
            - d_ce * d_ce
            + 2.0 * d_ce * r1 * math.cos(alpha)
        )

    # The paper's correction point is on the positive-x branch. Scan for
    # sign changes, then use bisection; this avoids adding a SciPy dependency.
    max_x = max(
        20.0 * r1,
        abs(float(initial_x)) + 10.0 * r1 + 1.0,
        y_init + 10.0 * r1 + 1.0,
    )
    sample_count = 40000
    xs = np.linspace(0.0, max_x, sample_count + 1)
    roots = []
    x_left = float(xs[0])
    f_left = residual(x_left)
    if math.isfinite(f_left) and abs(f_left) <= 1e-10:
        roots.append(x_left)

    for x_right_value in xs[1:]:
        x_right = float(x_right_value)
        f_right = residual(x_right)
        if math.isfinite(f_left) and math.isfinite(f_right):
            if abs(f_right) <= 1e-10:
                roots.append(x_right)
            elif f_left * f_right < 0.0:
                lo, hi = x_left, x_right
                flo = f_left
                for _ in range(80):
                    mid = 0.5 * (lo + hi)
                    fmid = residual(mid)
                    if not math.isfinite(fmid):
                        break
                    if abs(fmid) <= 1e-12 or hi - lo <= 1e-10:
                        lo = hi = mid
                        break
                    if flo * fmid <= 0.0:
                        hi = mid
                    else:
                        lo = mid
                        flo = fmid
                roots.append(0.5 * (lo + hi))
        x_left = x_right
        f_left = f_right

    # Remove duplicates caused by a root landing exactly on a scan sample.
    unique_roots = []
    for root in sorted(roots):
        if root >= -1e-9 and (
            not unique_roots or abs(root - unique_roots[-1]) > 1e-5
        ):
            unique_roots.append(max(0.0, root))
    if not unique_roots:
        raise ValueError(
            "The paper's correction-point equation has no solution on x >= 0 "
            "for this endpoint and vehicle geometry. Change the goal or "
            "vehicle/steering parameters."
        )

    # The positive branch is the parking-side solution; if more than one
    # positive root exists, choose the one nearest the initial rear axle.
    x_correct = min(
        unique_roots, key=lambda value: abs(value - float(initial_x))
    )
    y_correct_mirrored = y_init - (
        float(initial_x) - x_correct
    ) * math.tan(theta_init)
    y_correct = side * y_correct_mirrored

    return {
        "correction_x": float(x_correct),
        "correction_y": float(y_correct),
        "Rmin": float(r_min),
        "Lmin": float(l_min),
        "Amin": float(a_min),
        "x_r": float(x_r),
        "y_r": float(side * y_r),
        "theta_r": float(side * theta_r),
        "x_cl": float(x_cl),
        "y_cl": float(side * y_cl),
        "R1": float(r1),
        "mu": float(side * mu),
        "residual": float(residual(x_correct)),
    }
