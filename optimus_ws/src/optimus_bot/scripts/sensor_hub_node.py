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
Optimus sensor hub bridge (Arduino Nano, firmware/optimus_sensor_hub).

Reads the hub's checksummed ASCII lines from USB serial and publishes:

  /imu/data_raw              sensor_msgs/Imu            imu_link, 50 Hz
                             (no orientation: orientation_covariance[0] = -1)
  /imu/mag                   sensor_msgs/MagneticField  imu_link (MPU9250 only)
  /tof/front|rear|left|right sensor_msgs/Range          tof_<dir>_link, 20 Hz
                             (no target in range -> range = max_range, which
                             Nav2's RangeSensorLayer uses to clear the cone)
  /amr/estop_button          std_msgs/Bool              transient-local, on change + 1 Hz
  /amr/sensor_hub/battery    sensor_msgs/BatteryState   1 Hz (system manager
                             republishes it on /amr/battery_state)
  /amr/sensor_hub/status     std_msgs/String (JSON)     2 Hz, for health + dashboard

The serial port is re-opened automatically if the Nano is unplugged.
Keep the robot still for the first ~2 s after the hub connects: the gyro
bias is estimated from those samples.
"""

import json
import math
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import BatteryState, Imu, MagneticField, Range
from std_msgs.msg import Bool, String

try:
    import serial  # python3-serial
except ImportError:  # pragma: no cover - reported at runtime
    serial = None

# ----------------------------------------------------------------------------
# Protocol and unit conversion (pure functions, unit-tested)
# ----------------------------------------------------------------------------

G = 9.80665
ACCEL_LSB_PER_G = 8192.0        # +-4 g
GYRO_LSB_PER_DPS = 65.5         # +-500 dps
MAG_UT_PER_LSB = 0.15           # AK8963 16-bit
TOF_NAMES = ('front', 'rear', 'left', 'right')
TOF_STATUS_VALID = 11
TOF_STATUS_STALE = 254
TOF_STATUS_MISSING = 255
IMU_MODELS = {'0x71': 'MPU9250', '0x73': 'MPU9255', '0x70': 'MPU6500 (no magnetometer)'}

# 8S LiFePO4 resting voltage per cell -> state of charge.
LIFEPO4_CURVE = (
    (2.50, 0.00), (2.80, 0.05), (3.00, 0.09), (3.20, 0.17), (3.22, 0.20),
    (3.25, 0.30), (3.27, 0.40), (3.30, 0.70), (3.32, 0.90), (3.35, 0.99),
    (3.40, 1.00),
)


def checksum(payload: str) -> int:
    cs = 0
    for ch in payload.encode('ascii', 'replace'):
        cs ^= ch
    return cs


def parse_line(raw: str):
    """Validate '$payload*XX' and return the payload fields, or None."""
    line = raw.strip()
    if not line.startswith('$') or len(line) < 5 or line[-3] != '*':
        return None
    payload = line[1:-3]
    try:
        expected = int(line[-2:], 16)
    except ValueError:
        return None
    if checksum(payload) != expected:
        return None
    return payload.split(',')


def imu_to_si(ax, ay, az, gx, gy, gz):
    """Raw MPU counts -> (accel m/s^2 tuple, gyro rad/s tuple)."""
    acc = tuple(v / ACCEL_LSB_PER_G * G for v in (ax, ay, az))
    gyr = tuple(math.radians(v / GYRO_LSB_PER_DPS) for v in (gx, gy, gz))
    return acc, gyr


def mag_to_imu_frame(mx, my, mz):
    """AK8963 counts -> Tesla in the MPU accel/gyro axes (x=my, y=mx, z=-mz)."""
    k = MAG_UT_PER_LSB * 1e-6
    return (my * k, mx * k, -mz * k)


def tof_reading(mm: int, status: int, min_range: float, max_range: float,
                require_valid_status: bool = True):
    """
    Return (range_m, state) for one ToF sample.

    state: 'ok' (target), 'clear' (no target within max_range),
           'stale' (no fresh sample), 'missing' (sensor not detected).
    """
    if status == TOF_STATUS_MISSING:
        return None, 'missing'
    if status == TOF_STATUS_STALE:
        return None, 'stale'
    rng = mm / 1000.0
    valid = (status == TOF_STATUS_VALID) or not require_valid_status
    if not valid or mm >= 8000 or rng > max_range:
        return max_range, 'clear'
    return max(rng, min_range), 'ok'


def battery_soc(pack_v: float, cells: int) -> float:
    """Rough LiFePO4 state of charge from pack voltage (0..1)."""
    if cells <= 0:
        return float('nan')
    v = pack_v / cells
    pts = LIFEPO4_CURVE
    if v <= pts[0][0]:
        return 0.0
    if v >= pts[-1][0]:
        return 1.0
    for (v0, s0), (v1, s1) in zip(pts, pts[1:]):
        if v0 <= v <= v1:
            return s0 + (s1 - s0) * (v - v0) / (v1 - v0)
    return float('nan')


# ----------------------------------------------------------------------------
# ROS node
# ----------------------------------------------------------------------------

class SensorHubNode(Node):

    def __init__(self):
        super().__init__('optimus_sensor_hub')
        p = self.declare_parameter
        self.port = p('port', '/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0').value
        self.baud = int(p('baud', 115200).value)
        self.imu_frame = p('imu_frame', 'imu_link').value
        self.tof_frame_fmt = p('tof_frame_format', 'tof_{}_link').value
        self.tof_min = float(p('tof_min_range', 0.03).value)
        self.tof_max = float(p('tof_max_range', 1.2).value)
        self.tof_fov = float(p('tof_field_of_view', 0.44).value)  # 25 deg
        self.tof_require_valid = bool(p('tof_require_valid_status', True).value)
        self.bias_samples = int(p('gyro_bias_samples', 100).value)
        # Any axis above this while sampling the bias means the robot moved.
        self.bias_max_rate = float(p('gyro_bias_max_rate', 0.2).value)  # rad/s
        self.divider = float(p('battery_divider_ratio', 28.0).value)
        self.batt_scale = float(p('battery_voltage_scale', 1.0).value)
        self.batt_cells = int(p('battery_cells', 8).value)
        self.batt_min_v = float(p('battery_present_min_v', 10.0).value)
        self.gyro_var = float(p('gyro_variance', 4e-4).value)
        self.accel_var = float(p('accel_variance', 2.5e-3).value)

        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', qos_profile_sensor_data)
        self.mag_pub = self.create_publisher(MagneticField, '/imu/mag', qos_profile_sensor_data)
        self.tof_pubs = {
            n: self.create_publisher(Range, f'/tof/{n}', qos_profile_sensor_data)
            for n in TOF_NAMES
        }
        latched = QoSProfile(depth=1)
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.estop_pub = self.create_publisher(Bool, '/amr/estop_button', latched)
        self.batt_pub = self.create_publisher(BatteryState, '/amr/sensor_hub/battery', 10)
        self.status_pub = self.create_publisher(String, '/amr/sensor_hub/status', latched)

        self._lock = threading.Lock()
        self._connected = False
        self._last_line = 0.0
        self._rx_lines = 0
        self._rx_errors = 0
        self._imu_times = []
        self._hub = {}               # last $S fields
        self._tof = {n: {'state': 'missing', 'range': None} for n in TOF_NAMES}
        self._estop = None
        self._pack_v = None
        self._soc = None
        self._bias = None
        self._bias_acc = []
        self._last_error = ''

        self.create_timer(0.5, self._publish_status)
        self.create_timer(1.0, self._publish_slow)

        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._serial_loop, daemon=True)
        self._thread.start()
        self.get_logger().info(f'Sensor hub bridge on {self.port} @ {self.baud}')

    # ------------------------------------------------------------ serial
    def _serial_loop(self):
        if serial is None:
            self._last_error = 'python3-serial is not installed'
            self.get_logger().error(self._last_error)
            return
        while not self._stop.is_set():
            try:
                with serial.Serial(self.port, self.baud, timeout=0.5) as ser:
                    self.get_logger().info('Sensor hub connected')
                    self._bias, self._bias_acc = None, []
                    ser.reset_input_buffer()
                    while not self._stop.is_set():
                        raw = ser.readline()
                        if not raw:
                            if time.time() - self._last_line > 2.0:
                                self._set_connected(False)
                            continue
                        self._handle(raw.decode('ascii', 'replace'))
            except (OSError, serial.SerialException) as exc:
                msg = f'Sensor hub serial: {exc}'
                if msg != self._last_error:
                    self.get_logger().warn(msg)
                self._last_error = msg
            self._set_connected(False)
            self._stop.wait(2.0)

    def _set_connected(self, value):
        with self._lock:
            self._connected = value

    def _handle(self, text):
        fields = parse_line(text)
        if fields is None:
            if text.strip():
                self._rx_errors += 1
            return
        self._rx_lines += 1
        self._last_line = time.time()
        self._set_connected(True)
        try:
            kind = fields[0]
            if kind == 'I' and len(fields) == 11:
                self._on_imu([int(v) for v in fields[2:]])
            elif kind == 'T' and len(fields) == 10:
                self._on_tof([int(v) for v in fields[2:]])
            elif kind == 'S' and len(fields) == 11:
                self._on_status(fields)
        except ValueError:
            self._rx_errors += 1

    # ------------------------------------------------------------ handlers
    def _on_imu(self, v):
        acc, gyr = imu_to_si(*v[0:6])
        now = time.time()
        self._imu_times = [t for t in self._imu_times if now - t < 2.0] + [now]

        if self._bias is None:
            # Estimate gyro bias while the robot is still; restart if it moves.
            if max(abs(g) for g in gyr) > self.bias_max_rate:
                self._bias_acc = []
            else:
                self._bias_acc.append(gyr)
            if len(self._bias_acc) >= self.bias_samples:
                n = len(self._bias_acc)
                self._bias = tuple(sum(s[i] for s in self._bias_acc) / n for i in range(3))
                self.get_logger().info(
                    'Gyro bias (rad/s): ' + ', '.join(f'{b:+.4f}' for b in self._bias))
        bias = self._bias or (0.0, 0.0, 0.0)

        stamp = self.get_clock().now().to_msg()
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = self.imu_frame
        msg.orientation_covariance[0] = -1.0
        (msg.angular_velocity.x, msg.angular_velocity.y,
         msg.angular_velocity.z) = (gyr[0] - bias[0], gyr[1] - bias[1], gyr[2] - bias[2])
        (msg.linear_acceleration.x, msg.linear_acceleration.y,
         msg.linear_acceleration.z) = acc
        for i in (0, 4, 8):
            msg.angular_velocity_covariance[i] = self.gyro_var
            msg.linear_acceleration_covariance[i] = self.accel_var
        self.imu_pub.publish(msg)

        if self._hub.get('mag') and any(v[6:9]):
            m = MagneticField()
            m.header.stamp = stamp
            m.header.frame_id = self.imu_frame
            m.magnetic_field.x, m.magnetic_field.y, m.magnetic_field.z = mag_to_imu_frame(*v[6:9])
            self.mag_pub.publish(m)

    def _on_tof(self, v):
        stamp = self.get_clock().now().to_msg()
        for i, name in enumerate(TOF_NAMES):
            mm, st = v[2 * i], v[2 * i + 1]
            rng, state = tof_reading(mm, st, self.tof_min, self.tof_max, self.tof_require_valid)
            with self._lock:
                self._tof[name] = {'state': state, 'range': rng}
            if rng is None:
                continue
            r = Range()
            r.header.stamp = stamp
            r.header.frame_id = self.tof_frame_fmt.format(name)
            r.radiation_type = Range.INFRARED
            r.field_of_view = self.tof_fov
            r.min_range = self.tof_min
            r.max_range = self.tof_max
            r.range = float(rng)
            self.tof_pubs[name].publish(r)

    def _on_status(self, f):
        hub = {
            'fw': f[2],
            'whoami': f[3],
            'mag': f[4] == '1',
            'tof_mask': int(f[5]),
            'estop': f[6] == '1',
            'batt_pin_mv': int(f[7]),
            'temp_c': int(f[8]) / 10.0,
            'loop_hz': int(f[9]),
            'i2c_errors': int(f[10]),
        }
        changed = self._estop is None or hub['estop'] != self._estop
        with self._lock:
            self._hub = hub
            self._estop = hub['estop']
            pack = hub['batt_pin_mv'] / 1000.0 * self.divider * self.batt_scale
            if pack >= self.batt_min_v:
                self._pack_v = pack if self._pack_v is None else 0.8 * self._pack_v + 0.2 * pack
                self._soc = battery_soc(self._pack_v, self.batt_cells)
            else:
                self._pack_v, self._soc = None, None
        if changed:
            if hub['estop']:
                self.get_logger().warn('Hardware E-stop button PRESSED')
            else:
                self.get_logger().info('Hardware E-stop button released')
            self.estop_pub.publish(Bool(data=hub['estop']))

    # ------------------------------------------------------------ periodic
    def _publish_slow(self):
        with self._lock:
            connected, estop, pack, soc = self._connected, self._estop, self._pack_v, self._soc
        if connected and estop is not None:
            self.estop_pub.publish(Bool(data=estop))
        if connected and pack is not None:
            b = BatteryState()
            b.header.stamp = self.get_clock().now().to_msg()
            b.voltage = float(pack)
            b.percentage = float(soc) if soc is not None else float('nan')
            b.current = float('nan')
            b.charge = b.capacity = b.design_capacity = float('nan')
            b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
            b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIFE
            b.present = True
            b.location = 'sensor_hub'
            self.batt_pub.publish(b)

    def _publish_status(self):
        now = time.time()
        with self._lock:
            hub = dict(self._hub)
            tof = {k: dict(v) for k, v in self._tof.items()}
            connected = self._connected
            pack, soc = self._pack_v, self._soc
        if not connected:
            tof = {k: {'state': 'missing', 'range': None} for k in TOF_NAMES}
        imu_hz = len([t for t in self._imu_times if now - t < 2.0]) / 2.0
        whoami = hub.get('whoami', 'none')
        status = {
            'connected': connected,
            'port': self.port,
            'last_line_age': round(now - self._last_line, 2) if self._last_line else None,
            'rx_lines': self._rx_lines,
            'rx_errors': self._rx_errors,
            'error': '' if connected else self._last_error,
            'firmware': hub.get('fw'),
            'loop_hz': hub.get('loop_hz'),
            'i2c_errors': hub.get('i2c_errors'),
            'imu': {
                'ok': connected and whoami != 'none' and imu_hz > 10,
                'model': IMU_MODELS.get(whoami, 'not detected' if whoami == 'none' else whoami),
                'magnetometer': bool(hub.get('mag')),
                'rate_hz': round(imu_hz, 1),
                'temperature_c': hub.get('temp_c'),
                'gyro_bias_ready': self._bias is not None,
            },
            'tof': tof,
            'tof_max_range': self.tof_max,
            'estop_pressed': hub.get('estop') if connected else None,
            'battery': {
                'voltage': round(pack, 2) if pack is not None else None,
                'percentage': round(soc, 3) if soc is not None else None,
            },
        }
        self.status_pub.publish(String(data=json.dumps(status)))

    def destroy_node(self):
        self._stop.set()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SensorHubNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
