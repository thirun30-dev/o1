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

"""Driver and gyro-bias tests for the Pi I2C MPU9250 (no hardware needed)."""

import math
from pathlib import Path
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))

import mpu9250  # noqa: E402, I100
from pi_imu_node import GyroBias  # noqa: E402


class FakeBus:

    def __init__(self, who=0x71, mag=True):
        self.who = who
        self.mag = mag
        self.writes = []

    def write_byte_data(self, address, register, value):
        self.writes.append((address, register, value))

    def read_byte_data(self, address, register):
        if address == mpu9250.AK_ADDR:
            if not self.mag:
                raise OSError('no ack')
            return 0x48 if register == mpu9250.AK_WIA else 0x01
        return self.who

    def read_i2c_block_data(self, address, register, length):
        if register == mpu9250.AK_ASAX and address == mpu9250.AK_ADDR:
            return [128, 128, 128]
        if address == mpu9250.AK_ADDR:
            return [100, 0, 200, 0, 0x2C, 0x01, 0x10]    # little-endian 100, 200, 300
        # ax=0 ay=0 az=+1g, temp=0, gx=0 gy=0 gz=-655 (big-endian)
        return [0, 0, 0, 0, 0x20, 0x00, 0, 0, 0, 0, 0, 0, 0xFD, 0x71]


def make(**kwargs):
    imu = mpu9250.Mpu9250(FakeBus(**kwargs), sleep=lambda _: None)
    imu.setup()
    return imu


def test_scaling_and_sign():
    accel, gyro, temp = make().read()
    assert accel == pytest.approx((0.0, 0.0, mpu9250.G))
    assert gyro[2] == pytest.approx(math.radians(-10.0))
    assert temp == pytest.approx(21.0)


def test_mag_axes_follow_mpu_frame():
    assert make().read_mag() == pytest.approx((200 * 0.15e-6, 100 * 0.15e-6, -300 * 0.15e-6))


def test_board_without_magnetometer_still_works():
    imu = make(who=0x70, mag=False)
    assert not imu.has_mag
    assert imu.read_mag() is None


def test_unknown_chip_is_rejected():
    with pytest.raises(RuntimeError):
        make(who=0x00)


def test_gyro_bias_restarts_on_motion():
    bias = GyroBias(samples=3, max_rate=0.2)
    for sample in ((0.01, 0, 0), (0.01, 0, 0), (1.0, 0, 0), (0.02, 0, 0), (0.02, 0, 0)):
        bias.correct(sample)
    assert bias.value is None
    assert bias.correct((0.02, 0, 0)) == pytest.approx((0.0, 0.0, 0.0))


def test_config_matches_node_parameters():
    cfg = yaml.safe_load((ROOT / 'config' / 'pi_imu.yaml').read_text())
    text = (ROOT / 'scripts' / 'pi_imu_node.py').read_text()
    for key in cfg['optimus_pi_imu']['ros__parameters']:
        assert f"p('{key}'" in text, key
