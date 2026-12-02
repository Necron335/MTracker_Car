#!/usr/bin/env python3
"""Generate the three requested plots for one recorded clothoid run."""
from __future__ import annotations
import argparse, csv, json, math
from pathlib import Path
from typing import Any


def read_csv(path: Path):
    if not path.exists():
        raise FileNotFoundError(f"Missing data file: {path}")
    with path.open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def fmt(value: Any, unit: str = "", digits: int = 3) -> str:
    if value is None: return "n/a"
    try:
        v = float(value)
        if math.isinf(v): return "∞" if v > 0 else "-∞"
        return f"{v:.{digits}f}{unit}"
    except (TypeError, ValueError):
        return str(value)


def generate_plot(run_dir: str | Path) -> Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    d = Path(run_dir).expanduser().resolve()
    ref = read_csv(d / "reference_path.csv")
    odom = read_csv(d / "odometry.csv")
    steer_path = d / "steering.csv"
    steer = read_csv(steer_path) if steer_path.exists() else []
    meta_path = d / "parameters.json"
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}

    rx, ry = [float(r['x_m']) for r in ref], [float(r['y_m']) for r in ref]
    ox, oy = [float(r['x_m']) for r in odom], [float(r['y_m']) for r in odom]
    t = [float(r['t_rel_s']) for r in odom]
    speed = [float(r['linear_x_mps']) for r in odom]
    ts = [float(r['t_rel_s']) for r in steer]
    steering_deg = [float(r['steering_deg']) for r in steer]

    p = meta.get('parameters', {})
    g = meta.get('computed_geometry', {})
    summary = meta.get('plan_summary', {})
    rec = meta.get('recording', {})
    param_text = [
        'RUN PARAMETERS',
        f"Start: ({fmt(p.get('x0'))}, {fmt(p.get('y0'))}) m",
        f"End: ({fmt(p.get('xf'))}, {fmt(p.get('yf'))}) m",
        f"theta0: {fmt(p.get('theta0'), ' rad')}",
        f"arcRatio: {fmt(p.get('arcRatio'))}",
        f"Sampling ds: {fmt(p.get('ds'), ' m')}",
        f"Wheelbase: {fmt(p.get('wheelbase'), ' m')}",
        f"Wheel radius: {fmt(p.get('wheel_radius'), ' m')}",
        f"Speed setting: {fmt(p.get('constant_speed_mps'), ' m/s')}",
        f"Steering limit: {fmt(p.get('delta_max_deg'), ' deg')}",
        '', 'SOLVED DOUBLE-CLOTHOID',
        f"Rmin: {fmt(g.get('Rmin'), ' m')}",
        f"Lmin: {fmt(g.get('Lmin'), ' m')}",
        f"Larc: {fmt(g.get('Larc'), ' m')}",
        f"Turn signs: {g.get('turnSign1', 'n/a')}, {g.get('turnSign2', 'n/a')}",
        f"Path length: {fmt(summary.get('length'), ' m')}",
        f"Endpoint error: {fmt(summary.get('endpoint_error'), ' m', 6)}",
        '', f"Odometry frame: {rec.get('reference_frame', 'n/a')}",
        'Steering trace: commanded physical angle (not sensor feedback)',
    ]

    fig, axes = plt.subplots(3, 1, figsize=(13, 15), constrained_layout=True)
    ax = axes[0]
    ax.plot(rx, ry, label='Reference trajectory', linewidth=2.2)
    if ox: ax.plot(ox, oy, label='Measured odometry', linewidth=1.6)
    if rx: ax.scatter(rx[0], ry[0], marker='s', label='Reference start', zorder=5)
    if rx: ax.scatter(rx[-1], ry[-1], marker='*', s=100, label='Reference end', zorder=5)
    if ox: ax.scatter(ox[0], oy[0], marker='o', label='Odometry start', zorder=5)
    if ox: ax.scatter(ox[-1], oy[-1], marker='x', s=75, label='Odometry end', zorder=5)
    ax.set_title('1. Reference trajectory vs measured odometry')
    ax.set_xlabel(f"x [m] — frame {rec.get('reference_frame', 'n/a')}")
    ax.set_ylabel('y [m]'); ax.grid(True, alpha=.3); ax.axis('equal'); ax.legend(loc='best')
    ax.text(.99, .02, '\n'.join(param_text), transform=ax.transAxes, ha='right', va='bottom',
            fontsize=8, family='monospace', bbox={'boxstyle':'round', 'alpha':.12})

    ax = axes[1]
    if t: ax.plot(t, speed, linewidth=1.5, label='Measured speed')
    ax.axhline(0, linewidth=.8); ax.set_title('2. Measured vehicle speed')
    ax.set_xlabel('Time [s]'); ax.set_ylabel('Speed [m/s]'); ax.grid(True, alpha=.3); ax.legend(loc='best')

    ax = axes[2]
    if ts: ax.plot(ts, steering_deg, linewidth=1.5, label='Commanded steering angle')
    ax.axhline(0, linewidth=.8); ax.set_title('3. Commanded steering angle')
    ax.set_xlabel('Time [s]'); ax.set_ylabel('Virtual front-wheel angle [deg]')
    ax.grid(True, alpha=.3); ax.legend(loc='best')

    fig.suptitle(d.name, fontsize=14)
    png = d / 'run_plots.png'
    pdf = d / 'run_plots.pdf'
    fig.savefig(png, dpi=180, bbox_inches='tight')
    fig.savefig(pdf, bbox_inches='tight')
    plt.close(fig)
    return png


def main():
    parser = argparse.ArgumentParser(description='Plot one recorded clothoid run')
    parser.add_argument('run_dir')
    args = parser.parse_args()
    print(f'Saved: {generate_plot(args.run_dir)}')

if __name__ == '__main__': main()
