#!/usr/bin/env python3
# Copyright 2026 dk
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
UMBmark analysis (Borenstein & Feng, 1996) for Optimus.

Reads runs.csv written by umbmark_node.py and produces report.md,
report.json and umbmark.png in the same folder:

  ros2 run optimus_bot umbmark_analysis.py ~/optimus_data/umbmark/<session>

Error convention (all in the START frame of each run, metres):
  x = forward along the robot's initial heading, y = to its left (REP-103).
  epsilon = actual final pose (tape measure) - odometry final pose.

Score: E_max,syst = max(r_cw, r_ccw), where r is the distance of each
cluster's centre of gravity from the origin. Lower is better.

Calibration estimate: instead of the paper's closed-form equations (which
depend on its sign conventions), the two systematic errors it models -
unequal wheel diameters E_d = D_R / D_L and wheelbase error E_b =
b_actual / b_nominal - are fitted by simulating exactly how this tool
drives the square (odometry-perfect legs and in-place turns) and matching
the simulated end errors to the measured cluster centres.
"""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

# ----------------------------------------------------------------------------
# Measurement -> error
# ----------------------------------------------------------------------------


def two_point_error(dxf, dyf, dxr, dyr, point_spacing):
    """
    Return (ex, ey, etheta) of base_link from two marked body points.

    dxf/dyf: displacement of the FRONT point from its start mark,
    dxr/dyr: of the REAR point, in metres, start frame (x fwd, y left).
    point_spacing: distance between the two points along the body (m).
    base_link is midway between them (Optimus: hub motors at body centre).
    """
    ex = (dxf + dxr) / 2.0
    ey = (dyf + dyr) / 2.0
    eth = math.atan2(dyf - dyr, point_spacing + dxf - dxr)
    return ex, ey, eth


def rotate_into_start(dx, dy, yaw0):
    """Odometry delta (odom frame) -> start frame of the run."""
    c, s = math.cos(yaw0), math.sin(yaw0)
    return c * dx + s * dy, -s * dx + c * dy


# ----------------------------------------------------------------------------
# Square-run model with systematic errors
# ----------------------------------------------------------------------------


def _advance(pose, ds, dth):
    """Exact constant-curvature motion: ds along the arc, dth heading change."""
    x, y, th = pose
    if abs(dth) < 1e-12:
        return (x + ds * math.cos(th), y + ds * math.sin(th), th)
    r = ds / dth
    return (x + r * (math.sin(th + dth) - math.sin(th)),
            y - r * (math.cos(th + dth) - math.cos(th)),
            th + dth)


def simulate_square(side, direction, ed, eb, wheel_radius, wheel_separation):
    """
    Return the true end pose after driving an odometry-perfect square.

    Odometry assumes both wheels have radius r and the wheelbase is b.
    Truth: r_R = 2r*Ed/(Ed+1), r_L = 2r/(Ed+1) (same mean), b_true = Eb*b.
    Legs: odometry straight => equal wheel angles phi = L/r.
    Turns: odometry spins in place by 90 deg => phi_R = -phi_L = pi*b/(4r).
    Returns (x, y, theta) in the start frame; odometry believes (0, 0, 0).
    """
    r, b = wheel_radius, wheel_separation
    r_r = 2.0 * r * ed / (ed + 1.0)
    r_l = 2.0 * r / (ed + 1.0)
    b_true = eb * b
    sign = 1.0 if direction == 'ccw' else -1.0

    pose = (0.0, 0.0, 0.0)
    phi = side / r
    phi_turn = sign * math.pi * b / (4.0 * r)  # right wheel angle in the turn
    for _ in range(4):
        d_r, d_l = r_r * phi, r_l * phi
        pose = _advance(pose, (d_r + d_l) / 2.0, (d_r - d_l) / b_true)
        d_r, d_l = r_r * phi_turn, -r_l * phi_turn
        pose = _advance(pose, (d_r + d_l) / 2.0, (d_r - d_l) / b_true)
    x, y, th = pose
    return x, y, math.atan2(math.sin(th), math.cos(th))


def fit_systematic(cg_cw, cg_ccw, side, wheel_radius, wheel_separation, iters=30):
    """Least-squares fit of (Ed, Eb) to both cluster centres (Gauss-Newton)."""
    target = np.array([cg_cw[0], cg_cw[1], cg_ccw[0], cg_ccw[1]])

    def model(p):
        cw = simulate_square(side, 'cw', p[0], p[1], wheel_radius, wheel_separation)
        ccw = simulate_square(side, 'ccw', p[0], p[1], wheel_radius, wheel_separation)
        return np.array([cw[0], cw[1], ccw[0], ccw[1]])

    p = np.array([1.0, 1.0])
    for _ in range(iters):
        res = model(p) - target
        jac = np.zeros((4, 2))
        for k in range(2):
            h = 1e-6
            dp = p.copy()
            dp[k] += h
            jac[:, k] = (model(dp) - model(p)) / h
        step, *_ = np.linalg.lstsq(jac, -res, rcond=None)
        p = p + step
        if np.max(np.abs(step)) < 1e-10:
            break
    residual = model(p) - target
    return float(p[0]), float(p[1]), residual


# ----------------------------------------------------------------------------
# Session analysis
# ----------------------------------------------------------------------------


def load_runs(session: Path):
    rows = []
    with open(session / 'runs.csv', newline='') as f:
        for row in csv.DictReader(f):
            if row.get('status') != 'ok' or row.get('ex_m', '') == '':
                continue
            rows.append({
                'run': row['run'],
                'direction': row['direction'],
                'side_m': float(row['side_m']),
                'ex': float(row['ex_m']),
                'ey': float(row['ey_m']),
                'eth': float(row['eth_rad']) if row.get('eth_rad') not in (None, '') else None,
            })
    return rows


def cluster(rows, direction):
    pts = np.array([[r['ex'], r['ey']] for r in rows if r['direction'] == direction])
    if len(pts) == 0:
        return None
    cg = pts.mean(axis=0)
    spread = float(np.max(np.linalg.norm(pts - cg, axis=1))) if len(pts) > 1 else 0.0
    return {
        'n': int(len(pts)),
        'points': pts.tolist(),
        'cg': cg.tolist(),
        'r': float(np.linalg.norm(cg)),
        'spread_max': spread,
        'std': pts.std(axis=0, ddof=1).tolist() if len(pts) > 1 else [0.0, 0.0],
    }


def analyze(session: Path, wheel_radius=None, wheel_separation=None):
    session = Path(session).expanduser()
    meta = {}
    if (session / 'meta.json').exists():
        meta = json.loads((session / 'meta.json').read_text())
    r = wheel_radius or meta.get('wheel_radius', 0.0655)
    b = wheel_separation or meta.get('wheel_separation', 0.265)

    rows = load_runs(session)
    if not rows:
        raise SystemExit(f'No measured runs in {session / "runs.csv"}')
    sides = {row['side_m'] for row in rows}
    if len(sides) != 1:
        raise SystemExit(
            f'Runs use different square sizes {sorted(sides)}; analyse them separately')
    side = sides.pop()

    cw, ccw = cluster(rows, 'cw'), cluster(rows, 'ccw')
    result = {
        'session': str(session),
        'side_m': side,
        'wheel_radius': r,
        'wheel_separation': b,
        'cw': cw,
        'ccw': ccw,
    }
    if cw and ccw:
        result['e_max_syst'] = max(cw['r'], ccw['r'])
        ed, eb, residual = fit_systematic(cw['cg'], ccw['cg'], side, r, b)
        result['fit'] = {
            'Ed': ed,
            'Eb': eb,
            'residual_m': float(np.linalg.norm(residual)),
            'wheel_separation_corrected': b * eb,
            'wheel_radius_left_corrected': 2.0 * r / (ed + 1.0),
            'wheel_radius_right_corrected': 2.0 * r * ed / (ed + 1.0),
        }
        # How much of the measured error the 2-parameter model explains.
        noise = max(cw['spread_max'], ccw['spread_max'])
        result['fit']['trustworthy'] = (
            result['fit']['residual_m'] < max(0.25 * result['e_max_syst'], 0.5 * noise, 0.005))
    else:
        result['e_max_syst'] = None
        result['fit'] = None

    _write_plot(session, result)
    _write_report(session, result)
    (session / 'report.json').write_text(json.dumps(result, indent=2))
    return result


def _write_plot(session, res):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(6.5, 6.5), dpi=120)
    ax.axhline(0, color='#9aa6b9', lw=0.8)
    ax.axvline(0, color='#9aa6b9', lw=0.8)
    for key, color, label in (('cw', '#e11d2e', 'CW'), ('ccw', '#2f6bff', 'CCW')):
        c = res.get(key)
        if not c:
            continue
        pts = np.array(c['points']) * 1000.0
        cg = np.array(c['cg']) * 1000.0
        ax.scatter(pts[:, 0], pts[:, 1], s=36, color=color, alpha=0.75,
                   label=f'{label} runs ({c["n"]})')
        ax.scatter([cg[0]], [cg[1]], s=140, marker='X', color=color, edgecolor='black',
                   linewidth=0.8, label=f'{label} c.g.  r = {c["r"] * 1000:.1f} mm')
        ax.add_patch(plt.Circle((0, 0), c['r'] * 1000.0, fill=False, ls='--',
                                color=color, alpha=0.5))
    lim = max(20.0, *(abs(v) * 1000.0 * 1.25
                      for k in ('cw', 'ccw') if res.get(k)
                      for p in res[k]['points'] for v in p))
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_aspect('equal')
    ax.set_xlabel('ε x  (mm, forward)')
    ax.set_ylabel('ε y  (mm, left)')
    title = f'UMBmark • {res["side_m"]:.2f} m square'
    if res.get('e_max_syst') is not None:
        title += f'\nE_max,syst = {res["e_max_syst"] * 1000:.1f} mm'
    ax.set_title(title)
    ax.grid(alpha=0.25)
    ax.legend(loc='best', fontsize=8)
    fig.tight_layout()
    fig.savefig(session / 'umbmark.png')
    plt.close(fig)


def _write_report(session, res):
    mm = lambda v: f'{v * 1000:.1f}'  # noqa: E731
    lines = [f'# UMBmark report - {res["side_m"]:.2f} m square', '']
    if res.get('e_max_syst') is not None:
        lines += [f'**E_max,syst = {mm(res["e_max_syst"])} mm** (lower is better)', '']
    lines += ['| Cluster | Runs | x_cg (mm) | y_cg (mm) | r (mm) | max spread (mm) |',
              '|---|---|---|---|---|---|']
    for key in ('cw', 'ccw'):
        c = res.get(key)
        if c:
            lines.append(f'| {key.upper()} | {c["n"]} | {mm(c["cg"][0])} | {mm(c["cg"][1])} | '
                         f'{mm(c["r"])} | {mm(c["spread_max"])} |')
    lines += ['', '![UMBmark plot](umbmark.png)', '']
    fit = res.get('fit')
    if fit:
        lines += [
            '## Systematic error estimate', '',
            f'* Wheel diameter ratio E_d = D_R / D_L = **{fit["Ed"]:.5f}**',
            f'* Wheelbase factor E_b = b_actual / b_nominal = **{fit["Eb"]:.5f}**',
            f'* Model residual: {mm(fit["residual_m"])} mm'
            + ('' if fit['trustworthy'] else
               ' - **large: run-to-run (non-systematic) error dominates; do not apply blindly**'),
            '',
            'Suggested `config/drivetrain.yaml` values (verify with a second UMBmark):', '',
            f'* `wheel_separation: {fit["wheel_separation_corrected"]:.4f}` '
            f'(now {res["wheel_separation"]:.4f})',
            f'* left / right wheel radius {fit["wheel_radius_left_corrected"]:.5f} / '
            f'{fit["wheel_radius_right_corrected"]:.5f} m (now {res["wheel_radius"]:.5f} both). '
            'The drivetrain node has a single `wheel_radius`; per-wheel correction needs a '
            'code change and is only worth it if |E_d - 1| > 0.001.',
            '',
            'Note: a common scale error of both wheels cannot be seen on a closed square. '
            'Check distance separately (drive a measured straight line).',
        ]
    (session / 'report.md').write_text('\n'.join(lines) + '\n')


def main():
    ap = argparse.ArgumentParser(description='Analyse a UMBmark session folder.')
    ap.add_argument('session', help='folder containing runs.csv')
    ap.add_argument('--wheel-radius', type=float, default=None)
    ap.add_argument('--wheel-separation', type=float, default=None)
    args = ap.parse_args()
    res = analyze(Path(args.session), args.wheel_radius, args.wheel_separation)
    print((Path(args.session).expanduser() / 'report.md').read_text())
    if res.get('e_max_syst') is None:
        print('Need both CW and CCW runs for the UMBmark score.')


if __name__ == '__main__':
    main()
