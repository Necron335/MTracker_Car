import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from obstacle_aware_planner import (  # noqa: E402
    _car_polygon,
    _polygons_intersect,
    load_obstacles,
)


def test_example_obstacle_has_five_wall_sections():
    path = Path(__file__).resolve().parents[1] / "obstacles" / "example_recess.yaml"
    obstacle_map = load_obstacles(str(path))
    assert len(obstacle_map["rectangles"]) == 5
    assert obstacle_map["wall"]["opening_width_m"] == 1.0
    assert obstacle_map["wall"]["recess_depth_m"] == 0.3


def test_car_reference_offset_matches_vehicle_dimensions():
    polygon = _car_polygon(0.0, 0.0, math.pi, 0.29, 0.22, 0.035, 0.0)
    assert np.isclose(np.ptp(polygon[:, 0]), 0.29)
    assert np.isclose(np.ptp(polygon[:, 1]), 0.22)
    assert np.isclose(np.min(polygon[:, 0]), -0.255)
    assert np.isclose(np.max(polygon[:, 0]), 0.035)


def test_sat_detects_overlap_and_separation():
    square_a = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], dtype=float)
    square_b = np.array([[0.5, 0.5], [1.5, 0.5], [1.5, 1.5], [0.5, 1.5]])
    square_c = np.array([[2, 2], [3, 2], [3, 3], [2, 3]], dtype=float)
    assert _polygons_intersect(square_a, square_b)
    assert not _polygons_intersect(square_a, square_c)


def test_touching_counts_as_collision():
    first = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], dtype=float)
    touching = np.array([[1, 0], [2, 0], [2, 1], [1, 1]], dtype=float)
    assert _polygons_intersect(first, touching)


def test_example_reverse_recess_path_is_collision_free():
    from obstacle_aware_planner import search_collision_free_plan

    script_dir = Path(__file__).resolve().parents[1]
    obstacle_map = load_obstacles(
        str(script_dir / "obstacles" / "example_recess.yaml")
    )
    params = {
        "wheelbase": 0.190,
        "delta_max_deg": 14.9,
        "ds": 0.01,
        "x0": 0.0,
        "y0": 0.0,
        "xf": 1.75,
        "yf": 0.0,
        "theta0": 0.0,
        "arcRatio": 1.0,
        "constant_speed_mps": 0.05,
    }
    plan, path_x, path_y, path_yaw, search = search_collision_free_plan(
        params,
        obstacle_map,
        (0.0, 0.0, math.pi),
    )
    assert search["candidates_tested"] == 59
    assert search["collision_free"] > 0
    assert math.isclose(float(plan["end_x"]), 1.75, abs_tol=1e-4)
    assert np.isclose(path_x[-1], 1.75, atol=1e-4)
    assert np.isclose(path_y[-1], 0.0, atol=1e-4)
