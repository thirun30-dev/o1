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

"""Protocol and unit-conversion tests for sensor_hub_node.py."""

import importlib.util
import math
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope='module')
def hub():
    path = ROOT / 'scripts' / 'sensor_hub_node.py'
    spec = importlib.util.spec_from_file_location('sensor_hub_node', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def frame(hub, payload):
    return f'${payload}*{hub.checksum(payload):02X}\r\n'


def test_parse_valid_line(hub):
    fields = hub.parse_line(frame(hub, 'T,1000,250,11,8190,4,0,254,0,255'))
    assert fields == ['T', '1000', '250', '11', '8190', '4', '0', '254', '0', '255']


def test_parse_rejects_bad_checksum_and_garbage(hub):
    good = frame(hub, 'S,1,1.0.0,0x71,1,15,0,950,312,4000,0')
    bad = good[:-4] + ('00' if good[-4:-2] != '00' else '11') + '\r\n'
    assert hub.parse_line(bad) is None
    assert hub.parse_line('noise') is None
    assert hub.parse_line('$I,1,2*Z9') is None


def test_imu_scaling(hub):
    acc, gyr = hub.imu_to_si(0, 0, 8192, 0, 0, 655)
    assert acc[2] == pytest.approx(hub.G)
    assert gyr[2] == pytest.approx(math.radians(10.0))


def test_mag_axes_follow_mpu_frame(hub):
    x, y, z = hub.mag_to_imu_frame(100, 200, 300)
    assert (x, y, z) == pytest.approx((200 * 0.15e-6, 100 * 0.15e-6, -300 * 0.15e-6))


@pytest.mark.parametrize('mm,status,expected', [
    (250, 11, (0.25, 'ok')),
    (10, 11, (0.03, 'ok')),          # clamped to min_range
    (8190, 4, (1.2, 'clear')),       # out of range -> max_range clears the cone
    (1500, 11, (1.2, 'clear')),      # valid but beyond the trusted range
    (300, 4, (1.2, 'clear')),        # flagged invalid
    (0, 254, (None, 'stale')),
    (0, 255, (None, 'missing')),
])
def test_tof_reading(hub, mm, status, expected):
    rng, state = hub.tof_reading(mm, status, 0.03, 1.2)
    assert state == expected[1]
    if expected[0] is None:
        assert rng is None
    else:
        assert rng == pytest.approx(expected[0])


def test_battery_soc_lifepo4(hub):
    assert hub.battery_soc(8 * 3.40, 8) == pytest.approx(1.0)
    assert hub.battery_soc(8 * 2.50, 8) == pytest.approx(0.0)
    assert hub.battery_soc(26.0, 8) == pytest.approx(0.30)   # 3.25 V/cell
    assert 0.30 < hub.battery_soc(26.1, 8) < 0.40
    assert hub.battery_soc(30.0, 8) == 1.0


def test_nav2_tof_layer_in_both_costmaps():
    cfg = yaml.safe_load((ROOT / 'config' / 'nav2.yaml').read_text())
    for name in ('local_costmap', 'global_costmap'):
        params = cfg[name][name]['ros__parameters']
        assert 'tof_layer' in params['plugins']
        layer = params['tof_layer']
        assert layer['plugin'] == 'nav2_costmap_2d::RangeSensorLayer'
        expected = sorted(f'/tof/{d}' for d in ('front', 'rear', 'left', 'right'))
        assert sorted(layer['topics']) == expected
        assert layer['clear_on_max_reading'] is True


def test_config_matches_node_parameters(hub):
    cfg = yaml.safe_load((ROOT / 'config' / 'sensor_hub.yaml').read_text())
    params = cfg['optimus_sensor_hub']['ros__parameters']
    text = (ROOT / 'scripts' / 'sensor_hub_node.py').read_text()
    for key in params:
        assert f"p('{key}'" in text, key
