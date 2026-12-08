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
Publish the MPU9250 wired to the Raspberry Pi's I2C pins.

  /imu/data_raw       sensor_msgs/Imu            imu_link, 50 Hz
                      (no orientation: orientation_covariance[0] = -1)
  /imu/mag            sensor_msgs/MagneticField  imu_link (if the chip has one)
  /amr/pi_imu/status  std_msgs/String (JSON)     2 Hz, for the dashboard health list

Same topics as sensor_hub_node.py (Arduino Nano). Run only one of the two with
an IMU attached. Keep the robot still for ~2 s after start: the gyro bias is
averaged from those samples.
"""

import json
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField
from std_msgs.msg import String

from mpu9250 import Mpu9250, open_bus  # noqa: I100, I201 (same folder)


class GyroBias:
    """Average the gyro while still; start over if the robot moves."""

    def __init__(self, samples=100, max_rate=0.2):
        self.samples = samples
        self.max_rate = max_rate
        self.reset()

    def reset(self):
        self.value = None
        self._acc = []

    def correct(self, gyro):
        if self.value is None:
            if max(abs(g) for g in gyro) > self.max_rate:
                self._acc = []
            else:
                self._acc.append(gyro)
            if len(self._acc) >= self.samples:
                self.value = tuple(sum(s[i] for s in self._acc) / len(self._acc)
                                   for i in range(3))
        bias = self.value or (0.0, 0.0, 0.0)
        return tuple(g - b for g, b in zip(gyro, bias))


class PiImuNode(Node):

    def __init__(self):
        super().__init__('optimus_pi_imu')
        p = self.declare_parameter
        self.bus_number = int(p('i2c_bus', 1).value)
        self.address = int(p('i2c_address', 0x68).value)
        self.imu_frame = p('imu_frame', 'imu_link').value
        rate = float(p('rate_hz', 50.0).value)
        self.bias = GyroBias(int(p('gyro_bias_samples', 100).value),
                             float(p('gyro_bias_max_rate', 0.2).value))
        self.gyro_var = float(p('gyro_variance', 4e-4).value)
        self.accel_var = float(p('accel_variance', 2.5e-3).value)

        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', qos_profile_sensor_data)
        self.mag_pub = self.create_publisher(MagneticField, '/imu/mag', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/amr/pi_imu/status', 10)

        self.bus = None
        self.imu = None
        self._retry_at = 0.0
        self._last_error = ''
        self._times = []
        self._temp = None
        self._errors = 0

        self.create_timer(1.0 / rate, self._tick)
        self.create_timer(0.5, self._publish_status)

    def _connect(self):
        try:
            self.bus = open_bus(self.bus_number)
            imu = Mpu9250(self.bus, self.address)
            imu.setup()
        except (ImportError, OSError, RuntimeError) as exc:
            self._fail(str(exc))
            return
        self.imu = imu
        self._last_error = ''
        self.bias.reset()
        self.get_logger().info(
            f'{imu.model} on /dev/i2c-{self.bus_number} at 0x{self.address:02x}; '
            'keep still while the gyro bias is measured')

    def _fail(self, reason):
        if reason != self._last_error:
            self.get_logger().warn(f'IMU: {reason} (retrying)')
        self._last_error = reason
        if self.bus is not None:
            self.bus.close()
        self.bus = self.imu = None
        self._retry_at = time.monotonic() + 2.0

    def _tick(self):
        if self.imu is None:
            if time.monotonic() >= self._retry_at:
                self._connect()
            return
        try:
            accel, gyro, self._temp = self.imu.read()
            mag = self.imu.read_mag()
        except OSError as exc:
            self._errors += 1
            self._fail(str(exc))
            return
        calibrating = self.bias.value is None
        gyro = self.bias.correct(gyro)
        if calibrating and self.bias.value is not None:
            self.get_logger().info(
                'Gyro bias (rad/s): ' + ', '.join(f'{b:+.4f}' for b in self.bias.value))

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.imu_frame
        msg.orientation_covariance[0] = -1.0
        v = msg.angular_velocity
        v.x, v.y, v.z = gyro
        a = msg.linear_acceleration
        a.x, a.y, a.z = accel
        for i in (0, 4, 8):
            msg.angular_velocity_covariance[i] = self.gyro_var
            msg.linear_acceleration_covariance[i] = self.accel_var
        self.imu_pub.publish(msg)
        self._times.append(time.monotonic())

        if mag is not None:
            m = MagneticField()
            m.header = msg.header
            m.magnetic_field.x, m.magnetic_field.y, m.magnetic_field.z = mag
            self.mag_pub.publish(m)

    def _publish_status(self):
        now = time.monotonic()
        self._times = [t for t in self._times if now - t < 2.0]
        hz = len(self._times) / 2.0
        self.status_pub.publish(String(data=json.dumps({
            'ok': self.imu is not None and hz > 10,
            'model': self.imu.model if self.imu else 'not detected',
            'rate_hz': round(hz, 1),
            'temperature_c': None if self._temp is None else round(self._temp, 1),
            'gyro_bias_ready': self.bias.value is not None,
            'i2c_errors': self._errors,
            'error': self._last_error,
        })))


def main(args=None):
    rclpy.init(args=args)
    node = PiImuNode()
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
