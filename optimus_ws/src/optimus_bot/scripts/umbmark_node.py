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
UMBmark odometry test runner for Optimus (docs/testing/umbmark.md).

Drives a square using ONLY wheel odometry (/odom), N times clockwise and N
times counter-clockwise, asks the operator for the tape-measured end
position after every run, and writes the analysis report at the end.

  ros2 run optimus_bot umbmark_node.py --side 2.0 --runs 5

Robot must be in READY mode (no Nav2 / AMCL driving it) and the dashboard
joystick and the external gamepad must be idle. Ctrl+C or an E-STOP stops
the robot at once. Each run is saved immediately, so a session can be
continued later with --out <session folder>.
"""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import umbmark_analysis  # noqa: E402

CSV_FIELDS = [
    'run', 'direction', 'side_m', 'status', 'started', 'duration_s',
    'odom_end_x_m', 'odom_end_y_m', 'odom_end_yaw_rad',
    'front_dx_mm', 'front_dy_mm', 'rear_dx_mm', 'rear_dy_mm',
    'ex_m', 'ey_m', 'eth_rad', 'note',
]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Abort(Exception):
    pass


class UmbmarkDriver(Node):

    def __init__(self, args):
        super().__init__('umbmark')
        self.a = args
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(String, '/amr/system_state', self._state_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self._lock = threading.Lock()
        self.odom = None          # (x, y, yaw, t)
        self.state = None         # dict from /amr/system_state
        self.front_clear = None   # metres from the LiDAR, front +-25 deg
        self.stop_requested = False

    # ---------------------------------------------------------------- inputs
    def _odom_cb(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw, time.time())

    def _state_cb(self, msg):
        try:
            self.state = json.loads(msg.data)
        except ValueError:
            pass

    def _scan_cb(self, msg):
        best = float('inf')
        for i, r in enumerate(msg.ranges):
            a = wrap(msg.angle_min + i * msg.angle_increment)
            if abs(a) <= math.radians(25) and msg.range_min <= r <= msg.range_max:
                best = min(best, r)
        self.front_clear = best

    def pose(self):
        with self._lock:
            return self.odom

    # ---------------------------------------------------------------- output
    def send(self, v, w):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.cmd_pub.publish(t)

    def stop(self, hold=0.4):
        end = time.time() + hold
        while time.time() < end:
            self.send(0.0, 0.0)
            time.sleep(0.05)

    # ---------------------------------------------------------------- checks
    def estop(self):
        s = self.state or {}
        return bool(s.get('is_emergency_stop')) or s.get('state') == 'EMERGENCY_STOP'

    def check(self):
        if self.stop_requested:
            raise Abort('stopped by operator')
        if self.estop():
            raise Abort('EMERGENCY STOP')
        p = self.pose()
        if p is None or time.time() - p[3] > 0.4:
            raise Abort('/odom stopped updating')
        return p

    def preflight(self):
        deadline = time.time() + 5.0
        while time.time() < deadline and (self.pose() is None or self.state is None):
            time.sleep(0.1)
        if self.pose() is None:
            return 'No /odom. Is the robot bringup running?'
        if self.state is None and not self.a.force:
            return 'No /amr/system_state (system manager). Use --force to run without it.'
        if self.state and self.state.get('state') not in ('READY',) and not self.a.force:
            return (f"Robot mode is {self.state.get('state')}. Switch to READY so Nav2/AMCL "
                    'do not drive it (or --force).')
        if self.estop():
            return 'E-STOP is active. Clear it first.'
        return None

    def wait_for_clear(self):
        """Pause (robot stopped) while something is close ahead."""
        if self.a.no_obstacle_check or self.front_clear is None:
            return
        if self.front_clear >= self.a.obstacle_stop:
            return
        print(f'\n  ! obstacle {self.front_clear:.2f} m ahead - paused', flush=True)
        t0 = time.time()
        while self.front_clear is not None and self.front_clear < self.a.obstacle_stop:
            self.send(0.0, 0.0)
            self.check()
            if time.time() - t0 > 30.0:
                raise Abort('blocked for 30 s')
            time.sleep(0.05)
        print('  path clear - continuing', flush=True)

    # ---------------------------------------------------------------- motion
    def drive_leg(self, start_xy, leg_yaw, length):
        ux, uy = math.cos(leg_yaw), math.sin(leg_yaw)
        v = 0.0
        dt = 1.0 / 50.0
        t_end = time.time() + length / 0.03 + 20.0
        while True:
            x, y, yaw, _ = self.check()
            along = (x - start_xy[0]) * ux + (y - start_xy[1]) * uy
            cross = -(x - start_xy[0]) * uy + (y - start_xy[1]) * ux
            remaining = length - along
            if remaining <= self.a.pos_tol:
                break
            if time.time() > t_end:
                raise Abort('leg timed out')
            self.wait_for_clear()
            v_brake = math.sqrt(2.0 * self.a.accel * max(remaining, 0.0))
            v = min(self.a.speed, v + self.a.accel * dt, max(v_brake, 0.03))
            heading_cmd = leg_yaw - math.atan2(cross, 0.30)   # steer back onto the line
            w = max(-0.3, min(0.3, 2.0 * wrap(heading_cmd - yaw)))
            self.send(v, w)
            time.sleep(dt)
        self.stop(self.a.settle)

    def turn_to(self, target_yaw):
        w = 0.0
        dt = 1.0 / 50.0
        t_end = time.time() + 30.0
        while True:
            _, _, yaw, _ = self.check()
            err = wrap(target_yaw - yaw)
            if abs(err) <= math.radians(self.a.yaw_tol_deg):
                break
            if time.time() > t_end:
                raise Abort('turn timed out')
            w_brake = math.sqrt(2.0 * self.a.ang_accel * abs(err))
            w = min(self.a.turn_speed, abs(w) + self.a.ang_accel * dt, max(w_brake, 0.06))
            self.send(0.0, math.copysign(w, err))
            time.sleep(dt)
        self.stop(self.a.settle)

    def run_square(self, direction):
        """Odometry-perfect square; returns odom end pose in the start frame."""
        x0, y0, yaw0, _ = self.check()
        turn = math.pi / 2 if direction == 'ccw' else -math.pi / 2
        leg_yaw = yaw0
        corner = (x0, y0)
        for leg in range(4):
            print(f'  leg {leg + 1}/4 ...', flush=True)
            self.drive_leg(corner, leg_yaw, self.a.side)
            corner = (corner[0] + self.a.side * math.cos(leg_yaw),
                      corner[1] + self.a.side * math.sin(leg_yaw))
            leg_yaw = wrap(leg_yaw + turn)
            self.turn_to(leg_yaw)
        x, y, yaw, _ = self.check()
        ex, ey = umbmark_analysis.rotate_into_start(x - x0, y - y0, yaw0)
        return ex, ey, wrap(yaw - yaw0)


# -------------------------------------------------------------------- CLI


def ask_float(prompt):
    while True:
        s = input(prompt).strip().lower()
        if s in ('skip', 's'):
            return None
        try:
            return float(s)
        except ValueError:
            print('    number in mm please (or "skip" to fill in runs.csv later)')


def measure(args):
    print("  Measure each point's offset from ITS start mark, in mm:")
    print("    dx = along the start line (+ = forward), dy = across it (+ = to the robot's left)")
    dxf = ask_float('    FRONT point dx: ')
    if dxf is None:
        return None
    dyf = ask_float('    FRONT point dy: ')
    dxr = ask_float('    REAR  point dx: ')
    dyr = ask_float('    REAR  point dy: ')
    if None in (dyf, dxr, dyr):
        return None
    return dxf, dyf, dxr, dyr


def next_run_number(path):
    if not path.exists():
        return 1
    with open(path, newline='') as f:
        runs = [int(r['run']) for r in csv.DictReader(f) if r.get('run', '').isdigit()]
    return max(runs, default=0) + 1


def load_drivetrain():
    try:
        from ament_index_python.packages import get_package_share_directory
        import yaml
        p = Path(get_package_share_directory('optimus_bot')) / 'config' / 'drivetrain.yaml'
        prm = yaml.safe_load(p.read_text())['optimus_drivetrain_node']['ros__parameters']
        return float(prm['wheel_radius']), float(prm['wheel_separation'])
    except Exception:  # noqa: BLE001 - fall back to the documented values
        return 0.0655, 0.265


def parse_args(argv):
    ap = argparse.ArgumentParser(description='UMBmark odometry test (square path, CW + CCW).')
    ap.add_argument('--side', type=float, default=2.0, help='square side length in m (paper: 4)')
    ap.add_argument('--runs', type=int, default=5, help='runs per direction')
    ap.add_argument('--only', choices=['cw', 'ccw'], help='run one direction only')
    ap.add_argument('--speed', type=float, default=0.20, help='max linear speed m/s')
    ap.add_argument('--turn-speed', type=float, default=0.40, help='max turn rate rad/s')
    ap.add_argument('--accel', type=float, default=0.25, help='m/s^2')
    ap.add_argument('--ang-accel', type=float, default=0.8, help='rad/s^2')
    ap.add_argument('--pos-tol', type=float, default=0.003, help='leg end tolerance m')
    ap.add_argument('--yaw-tol-deg', type=float, default=0.25, help='turn tolerance deg')
    ap.add_argument('--settle', type=float, default=0.6, help='pause after each segment s')
    ap.add_argument('--point-spacing', type=float, default=0.60,
                    help='distance between the FRONT and REAR measuring points (m)')
    ap.add_argument('--obstacle-stop', type=float, default=0.45,
                    help='pause if the LiDAR sees anything closer ahead (m from LiDAR)')
    ap.add_argument('--no-obstacle-check', action='store_true')
    ap.add_argument('--out',
                    help='session folder (default: new folder under ~/optimus_data/umbmark)')
    ap.add_argument('--force', action='store_true', help='skip the READY-mode check')
    return ap.parse_args(argv)


def main():
    args = parse_args(remove_ros_args(sys.argv)[1:])
    out = Path(args.out).expanduser() if args.out else (
        Path.home() / 'optimus_data' / 'umbmark' / time.strftime('%Y%m%d_%H%M%S'))
    out.mkdir(parents=True, exist_ok=True)
    csv_path = out / 'runs.csv'
    r, b = load_drivetrain()
    meta_path = out / 'meta.json'
    if not meta_path.exists():
        meta_path.write_text(json.dumps({
            'wheel_radius': r, 'wheel_separation': b, 'side_m': args.side,
            'point_spacing_m': args.point_spacing, 'created': time.strftime('%Y-%m-%d %H:%M:%S'),
        }, indent=2))

    rclpy.init()
    node = UmbmarkDriver(args)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    try:
        problem = node.preflight()
        if problem:
            print(f'Cannot start: {problem}')
            return
        need_space = args.side + 0.8
        print(f'\nUMBmark session: {out}')
        print(f'Square {args.side:.2f} m '
              f'(clear floor about {need_space:.1f} x {need_space:.1f} m), '
              f'{args.speed:.2f} m/s, wheel_radius {r} m, wheel_separation {b} m')
        print('CW = right turns, CCW = left turns. The square starts straight ahead.\n')

        directions = [args.only] if args.only else ['cw', 'ccw']
        new_file = not csv_path.exists()
        with open(csv_path, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            if new_file:
                writer.writeheader()
                f.flush()
            for direction in directions:
                done = 0
                while done < args.runs:
                    run_no = next_run_number(csv_path)
                    label = f'{direction.upper()} run {done + 1}/{args.runs}'
                    s = input(f'\n[{label}] Put the robot on the start marks, then Enter to start '
                              '(s = skip direction, q = quit): ').strip().lower()
                    if s == 'q':
                        return
                    if s == 's':
                        break
                    if node.preflight():
                        print(f'  Not ready: {node.preflight()}')
                        continue
                    for n in (3, 2, 1):
                        print(f'  starting in {n} ...', flush=True)
                        time.sleep(1.0)
                    t0 = time.time()
                    row = {'run': run_no, 'direction': direction, 'side_m': args.side,
                           'started': time.strftime('%H:%M:%S')}
                    try:
                        oex, oey, oeth = node.run_square(direction)
                    except Abort as exc:
                        node.stop()
                        print(f'  ABORTED: {exc}. This run is not counted.')
                        row.update(status='aborted', note=str(exc),
                                   duration_s=f'{time.time() - t0:.1f}')
                        writer.writerow(row)
                        f.flush()
                        if node.estop():
                            input('  Clear the E-STOP on the dashboard, then press Enter ...')
                        continue
                    row.update(status='ok', duration_s=f'{time.time() - t0:.1f}',
                               odom_end_x_m=f'{oex:.5f}', odom_end_y_m=f'{oey:.5f}',
                               odom_end_yaw_rad=f'{oeth:.5f}')
                    print(f'  done in {time.time() - t0:.0f} s. Odometry thinks it ended at '
                          f'x {oex * 1000:+.1f} mm, y {oey * 1000:+.1f} mm, '
                          f'yaw {math.degrees(oeth):+.2f} deg.')
                    m = measure(args)
                    if m is None:
                        row['note'] = ('measurement pending - fill in the *_mm columns, '
                                       'then re-run the analysis')
                    else:
                        dxf, dyf, dxr, dyr = m
                        ax, ay, ath = umbmark_analysis.two_point_error(
                            dxf / 1000, dyf / 1000, dxr / 1000, dyr / 1000, args.point_spacing)
                        ex, ey, eth = ax - oex, ay - oey, wrap(ath - oeth)
                        row.update(front_dx_mm=dxf, front_dy_mm=dyf, rear_dx_mm=dxr,
                                   rear_dy_mm=dyr, ex_m=f'{ex:.5f}', ey_m=f'{ey:.5f}',
                                   eth_rad=f'{eth:.5f}')
                        print(f'  error: εx {ex * 1000:+.1f} mm, εy {ey * 1000:+.1f} mm, '
                              f'εθ {math.degrees(eth):+.2f} deg')
                    writer.writerow(row)
                    f.flush()
                    done += 1
    except KeyboardInterrupt:
        node.stop_requested = True
        print('\nStopping.')
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    try:
        res = umbmark_analysis.analyze(out)
        print('\n' + (out / 'report.md').read_text())
        if res.get('e_max_syst') is not None:
            print(f'E_max,syst = {res["e_max_syst"] * 1000:.1f} mm')
        print(f'Report and plot: {out}')
    except SystemExit as exc:
        print(f'No report yet: {exc}')


if __name__ == '__main__':
    main()
