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
MPU9250 on the Raspberry Pi's own I2C pins (SDA = pin 3, SCL = pin 5).

Run it directly on the Pi to check the wiring; ROS is not needed:

    python3 mpu9250.py            # keep the board still and flat

pi_imu_node.py uses the same driver. Register setup matches the Arduino
firmware (+-4 g, +-500 dps, 20 Hz low-pass), so both give the same units.
"""

import argparse
import math
import sys
import time

G = 9.80665
ACCEL_LSB_PER_G = 8192.0        # +-4 g
GYRO_LSB_PER_DPS = 65.5         # +-500 dps
MAG_UT_PER_LSB = 0.15           # AK8963 16-bit

AK_ADDR = 0x0C
SMPLRT_DIV, CONFIG, GYRO_CONFIG, ACCEL_CONFIG, ACCEL_CONFIG2 = 0x19, 0x1A, 0x1B, 0x1C, 0x1D
INT_PIN_CFG, ACCEL_XOUT_H, USER_CTRL, PWR_MGMT_1, WHO_AM_I = 0x37, 0x3B, 0x6A, 0x6B, 0x75
AK_WIA, AK_ST1, AK_HXL, AK_CNTL1, AK_ASAX = 0x00, 0x02, 0x03, 0x0A, 0x10

MODELS = {0x71: 'MPU9250', 0x73: 'MPU9255', 0x70: 'MPU6500 (no magnetometer)'}


def int16(high, low):
    value = (high << 8) | low
    return value - 0x10000 if value & 0x8000 else value


class Mpu9250:
    """Driver on an SMBus-like object (smbus2.SMBus or a test fake)."""

    def __init__(self, bus, address=0x68, sleep=time.sleep):
        self.bus = bus
        self.address = address
        self.sleep = sleep
        self.model = None
        self.has_mag = False
        self.mag_adjust = (1.0, 1.0, 1.0)

    def _write(self, address, register, value):
        self.bus.write_byte_data(address, register, value)
        self.sleep(0.01)

    def setup(self):
        """Reset and configure the chip. Raises OSError / RuntimeError."""
        who = self.bus.read_byte_data(self.address, WHO_AM_I)
        if who not in MODELS:
            raise RuntimeError(
                f'unknown chip at 0x{self.address:02x}: WHO_AM_I = 0x{who:02x}')
        self.model = MODELS[who]

        self._write(self.address, PWR_MGMT_1, 0x80)     # reset
        self.sleep(0.1)
        for register, value in (
                (PWR_MGMT_1, 0x01),                     # PLL clock
                (CONFIG, 0x04),                         # gyro low-pass 20 Hz
                (SMPLRT_DIV, 0x09),                     # 100 Hz
                (GYRO_CONFIG, 0x08),                    # +-500 dps
                (ACCEL_CONFIG, 0x08),                   # +-4 g
                (ACCEL_CONFIG2, 0x04),                  # accel low-pass 20 Hz
                (USER_CTRL, 0x00),                      # I2C master off
                (INT_PIN_CFG, 0x02)):                   # bypass: mag on main bus
            self._write(self.address, register, value)
        self._setup_mag()

    def _setup_mag(self):
        """Start the AK8963 magnetometer; many clone boards do not have one."""
        self.has_mag = False
        try:
            if self.bus.read_byte_data(AK_ADDR, AK_WIA) != 0x48:
                return
            self._write(AK_ADDR, AK_CNTL1, 0x00)
            self._write(AK_ADDR, AK_CNTL1, 0x0F)        # fuse ROM access
            asa = self.bus.read_i2c_block_data(AK_ADDR, AK_ASAX, 3)
            self.mag_adjust = tuple((v - 128) / 256.0 + 1.0 for v in asa)
            self._write(AK_ADDR, AK_CNTL1, 0x00)
            self._write(AK_ADDR, AK_CNTL1, 0x16)        # 16-bit, 100 Hz
            self.has_mag = True
        except OSError:
            pass

    def read(self):
        """Return (accel m/s^2, gyro rad/s, temperature degC)."""
        b = self.bus.read_i2c_block_data(self.address, ACCEL_XOUT_H, 14)
        raw = [int16(b[i], b[i + 1]) for i in range(0, 14, 2)]
        accel = tuple(v / ACCEL_LSB_PER_G * G for v in raw[0:3])
        gyro = tuple(math.radians(v / GYRO_LSB_PER_DPS) for v in raw[4:7])
        return accel, gyro, raw[3] / 333.87 + 21.0

    def read_mag(self):
        """Tesla in the accel/gyro axes, or None when there is no new sample."""
        if not self.has_mag or not self.bus.read_byte_data(AK_ADDR, AK_ST1) & 0x01:
            return None
        # HXL..HZH + ST2; reading ST2 releases the sample.
        m = self.bus.read_i2c_block_data(AK_ADDR, AK_HXL, 7)
        if m[6] & 0x08:                                 # overflow
            return None
        x, y, z = (int16(m[2 * i + 1], m[2 * i]) * self.mag_adjust[i]
                   * MAG_UT_PER_LSB * 1e-6 for i in range(3))
        return (y, x, -z)


def open_bus(number):
    from smbus2 import SMBus  # python3-smbus2, only needed on the Pi
    return SMBus(number)


# ----------------------------------------------------------------------------
# Hardware check
# ----------------------------------------------------------------------------

def check(number, address, samples=200):
    """Print a PASS/FAIL report. Returns the number of failures."""
    failures = 0

    def report(ok, text, hint=''):
        nonlocal failures
        failures += not ok
        print(f"[{'PASS' if ok else 'FAIL'}] {text}")
        if hint and not ok:
            print(f'       -> {hint}')
        return ok

    try:
        bus = open_bus(number)
    except ImportError:
        report(False, 'python3-smbus2 installed', 'sudo apt install python3-smbus2')
        return failures
    except PermissionError:
        report(False, f'access to /dev/i2c-{number}',
               'sudo usermod -aG i2c $USER, then log out and back in')
        return failures
    except FileNotFoundError:
        report(False, f'/dev/i2c-{number} exists',
               'add dtparam=i2c_arm=on to /boot/firmware/config.txt and reboot')
        return failures
    report(True, f'/dev/i2c-{number} opened')

    imu = Mpu9250(bus, address)
    try:
        imu.setup()
    except OSError as exc:
        report(False, f'chip answers at 0x{address:02x} ({exc})',
               'power off, check VCC=pin 1, GND=pin 6, SDA=pin 3, SCL=pin 5 and the solder '
               'joints; "sudo i2cdetect -y 1" must show 68 (69 if AD0 is high)')
        return failures
    except RuntimeError as exc:
        report(False, str(exc), 'this is not an MPU9250 / 9255 / 6500')
        return failures
    report(True, f'{imu.model} found at 0x{address:02x}')
    if imu.has_mag:
        report(True, 'magnetometer (AK8963) found at 0x0c')
    else:
        print('[WARN] no magnetometer. Gyro fusion still works; /imu/mag is not published.')

    time.sleep(0.1)
    accels, gyros, temp, errors = [], [], 0.0, 0
    for _ in range(samples):
        try:
            accel, gyro, temp = imu.read()
            accels.append(accel)
            gyros.append(gyro)
        except OSError:
            errors += 1
        time.sleep(0.01)
    report(errors == 0, f'{samples - errors}/{samples} reads succeeded',
           'loose or long wires; keep them under 30 cm')
    if not accels:
        return failures

    n = len(accels)
    mean_a = [sum(s[i] for s in accels) / n for i in range(3)]
    mean_g = [sum(s[i] for s in gyros) / n for i in range(3)]
    noise = math.sqrt(sum((s[2] - mean_g[2]) ** 2 for s in gyros) / n)
    norm = math.sqrt(sum(v * v for v in mean_a))
    print('       accel m/s^2  x={:+.2f} y={:+.2f} z={:+.2f}'.format(*mean_a))
    print('       gyro  deg/s  x={:+.2f} y={:+.2f} z={:+.2f}'.format(
        *(math.degrees(v) for v in mean_g)))
    print(f'       temperature  {temp:.1f} degC')
    report(abs(norm - G) < 1.0, f'gravity measures {norm:.2f} m/s^2 (expect 9.81)',
           'keep the board still; if it is still, the accelerometer is faulty')
    report(mean_a[2] > 0.9 * G, 'Z axis points up',
           'mount the board flat, components up, or set imu_roll/pitch in sensor_hub.xacro')
    report(max(abs(v) for v in mean_g) < 0.2 and noise < 0.05, 'gyro is quiet while still',
           'keep the board still and rerun')
    print('\nAll checks passed.' if not failures else f'\n{failures} check(s) failed.')
    return failures


def main():
    parser = argparse.ArgumentParser(description='Check an MPU9250 on the Pi I2C pins')
    parser.add_argument('--bus', type=int, default=1)
    parser.add_argument('--address', type=lambda v: int(v, 0), default=0x68)
    args = parser.parse_args()
    return 1 if check(args.bus, args.address) else 0


if __name__ == '__main__':
    sys.exit(main())
