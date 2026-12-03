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

"""Tests for the UMBmark analysis (scripts/umbmark_analysis.py)."""

import csv
import importlib.util
import json
import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
R, B = 0.0655, 0.265


@pytest.fixture(scope='module')
def um():
    path = ROOT / 'scripts' / 'umbmark_analysis.py'
    spec = importlib.util.spec_from_file_location('umbmark_analysis', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_perfect_robot_returns_to_start(um):
    for d in ('cw', 'ccw'):
        x, y, th = um.simulate_square(2.0, d, 1.0, 1.0, R, B)
        assert (x, y, th) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)


def test_wheelbase_error_under_turns(um):
    # Real wheelbase larger than odometry assumes -> each real turn is short
    # of 90 deg -> CCW run ends rotated clockwise (negative heading).
    _, _, th = um.simulate_square(2.0, 'ccw', 1.0, 1.01, R, B)
    assert th == pytest.approx(4 * (math.pi / 2) * (1 / 1.01 - 1), rel=1e-6)


@pytest.mark.parametrize('ed,eb', [(1.004, 1.0), (1.0, 0.985), (0.997, 1.012)])
def test_fit_recovers_systematic_errors(um, ed, eb):
    cw = um.simulate_square(3.0, 'cw', ed, eb, R, B)[:2]
    ccw = um.simulate_square(3.0, 'ccw', ed, eb, R, B)[:2]
    fed, feb, res = um.fit_systematic(cw, ccw, 3.0, R, B)
    assert fed == pytest.approx(ed, abs=1e-6)
    assert feb == pytest.approx(eb, abs=1e-6)
    assert max(abs(res)) < 1e-6


def test_two_point_error(um):
    # Pure shift: both points move the same.
    assert um.two_point_error(0.01, -0.02, 0.01, -0.02, 0.6) == pytest.approx((0.01, -0.02, 0.0))
    # Pure rotation about base_link by +2 deg (front moves left, rear right).
    a = math.radians(2.0)
    f = (0.3 * math.cos(a) - 0.3, 0.3 * math.sin(a))
    r = (-0.3 * math.cos(a) + 0.3, -0.3 * math.sin(a))
    ex, ey, eth = um.two_point_error(f[0], f[1], r[0], r[1], 0.6)
    assert (ex, ey) == pytest.approx((0.0, 0.0), abs=1e-12)
    assert eth == pytest.approx(a)


def test_rotate_into_start(um):
    # Moving +1 m along odom y while the run started facing +90 deg is "forward".
    assert um.rotate_into_start(0.0, 1.0, math.pi / 2) == pytest.approx((1.0, 0.0))


def test_session_report(um, tmp_path):
    ed, eb, side = 1.003, 1.008, 2.0
    fields = ['run', 'direction', 'side_m', 'status', 'ex_m', 'ey_m', 'eth_rad']
    with open(tmp_path / 'runs.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        n = 0
        for d in ('cw', 'ccw'):
            x, y, th = um.simulate_square(side, d, ed, eb, R, B)
            for k in range(5):
                n += 1
                jitter = (k - 2) * 0.002  # symmetric noise keeps the c.g. exact
                w.writerow({'run': n, 'direction': d, 'side_m': side, 'status': 'ok',
                            'ex_m': x + jitter, 'ey_m': y - jitter, 'eth_rad': th})
        w.writerow({'run': 99, 'direction': 'cw', 'side_m': side, 'status': 'aborted'})
    (tmp_path / 'meta.json').write_text(json.dumps({'wheel_radius': R, 'wheel_separation': B}))

    res = um.analyze(tmp_path)
    cw = um.simulate_square(side, 'cw', ed, eb, R, B)
    ccw = um.simulate_square(side, 'ccw', ed, eb, R, B)
    assert res['cw']['n'] == 5 and res['ccw']['n'] == 5
    assert res['e_max_syst'] == pytest.approx(max(math.hypot(*cw[:2]), math.hypot(*ccw[:2])))
    assert res['fit']['Ed'] == pytest.approx(ed, abs=1e-6)
    assert res['fit']['wheel_separation_corrected'] == pytest.approx(B * eb, abs=1e-7)
    for name in ('report.md', 'report.json', 'umbmark.png'):
        assert (tmp_path / name).stat().st_size > 0
