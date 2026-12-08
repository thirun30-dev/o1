#!/usr/bin/env python3
"""
FAKE Optimus for testing the app without hardware. All data here is invented.

Run it only on an isolated ROS domain so it can never mix with the real robot:
  ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tools/mock_robot.py
"""

import json
import math
import os
import sys

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from optimus_bot.srv import MapOperation, SetInitialPose, SetMode
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

R, SEP = 0.0655, 0.265
ROOM = (-4.0, 4.0, -3.0, 3.0)


def quat(yaw, q):
    q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)


class Mock(Node):
    def __init__(self):
        super().__init__('mock_optimus')
        self.x = self.y = self.yaw = self.v = self.w = 0.0
        self.wheels = [0.0, 0.0]
        self.cmd_at = 0.0
        self.mode, self.map_name, self.goal = 'READY', '', None
        self.nav, self.target, self.distance = 'IDLE', '', 0.0
        self.locations = []
        self.maps = ['warehouse_main']
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pub = self.create_publisher
        self.p = {n: pub(String, t, 10) for n, t in (
            ('state', '/amr/system_state'), ('health', '/amr/system_health'),
            ('nav', '/amr/navigation_status'), ('locations', '/amr/locations'),
            ('maps', '/amr/maps'))}
        self.odom = pub(Odometry, '/odom', 10)
        self.pose = pub(PoseStamped, '/amr/robot_pose', 10)
        self.amcl = pub(PoseWithCovarianceStamped, '/amcl_pose', latched)
        self.joints = pub(JointState, '/joint_states', 10)
        self.imu = pub(Imu, '/imu/data_raw', 10)
        self.scan = pub(LaserScan, '/scan', 10)
        self.battery = pub(BatteryState, '/amr/battery_state', 10)
        self.map = pub(OccupancyGrid, '/map', latched)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(String, '/amr/command', self.on_command, 10)
        self.create_subscription(String, '/amr/location_command', self.on_location, 10)
        self.create_service(SetMode, '/amr/set_mode', self.set_mode)
        self.create_service(MapOperation, '/amr/map_operation', self.map_operation)
        self.create_service(SetInitialPose, '/amr/set_initial_pose', self.initial_pose)
        for name, fn in (('emergency_stop', self.estop), ('reset_emergency_stop', self.reset),
                         ('cancel_navigation', self.cancel), ('reset_mapping', self.reset_map)):
            self.create_service(Trigger, '/amr/' + name, fn)
        self.create_timer(0.05, self.step)
        self.create_timer(0.5, self.slow)

    # ---- commands
    def on_cmd(self, msg):
        self.v, self.w = msg.linear.x, msg.angular.z
        self.cmd_at = self.now()

    def on_command(self, msg):
        c = json.loads(msg.data)
        if c['action'] == 'navigate_to_pose':
            self.start_goal(c['x'], c['y'], c['yaw'], 'operator goal')

    def on_location(self, msg):
        c = json.loads(msg.data)
        if c['action'] == 'save_location':
            self.locations = [l for l in self.locations if l['name'] != c['name']]
            self.locations.append({'id': c['name'].lower().replace(' ', '_'), 'name': c['name'],
                                   'x': c['x'], 'y': c['y'], 'yaw': c['yaw'],
                                   'map': self.map_name or 'warehouse_main'})
        elif c['action'] == 'delete_location':
            self.locations = [l for l in self.locations if l['name'] != c['name']]
        elif c['action'] == 'navigate_to_location':
            for l in self.locations:
                if l['name'] == c['name']:
                    self.start_goal(l['x'], l['y'], l['yaw'], l['name'])

    def start_goal(self, x, y, yaw, name):
        if self.mode == 'NAVIGATION':
            self.goal, self.target, self.nav = (x, y, yaw), name, 'NAVIGATING'

    def set_mode(self, req, res):
        if self.mode == 'EMERGENCY_STOP':
            res.success, res.message = False, 'System in EMERGENCY_STOP.'
            return res
        self.mode = req.mode
        if req.map_name:
            self.map_name = req.map_name
        if req.mode in ('MAPPING', 'LOCALIZATION'):
            self.publish_map()
        res.success, res.message = True, f'Mode {req.mode}'
        return res

    def map_operation(self, req, res):
        self.maps = sorted(set(self.maps + [req.map_name]))
        res.success, res.message = True, f"Map '{req.map_name}' saved successfully"
        return res

    def initial_pose(self, req, res):
        self.x, self.y, self.yaw = req.x, req.y, req.yaw
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = req.x, req.y
        quat(req.yaw, msg.pose.pose.orientation)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.0009
        msg.pose.covariance[35] = 0.001
        self.amcl.publish(msg)
        if self.mode == 'LOCALIZATION':
            self.mode = 'NAVIGATION'
        res.success, res.message = True, 'Initial AMCL pose published.'
        return res

    def estop(self, req, res):
        self.mode, self.goal, self.v, self.w = 'EMERGENCY_STOP', None, 0.0, 0.0
        res.success, res.message = True, 'Emergency stop engaged'
        return res

    def reset(self, req, res):
        self.mode = 'READY'
        res.success, res.message = True, 'Emergency stop reset'
        return res

    def cancel(self, req, res):
        self.goal, self.nav, self.v, self.w = None, 'CANCELED', 0.0, 0.0
        res.success, res.message = True, 'Navigation goal cancellation requested'
        return res

    def reset_map(self, req, res):
        self.publish_map()
        res.success, res.message = True, 'Map reset.'
        return res

    # ---- simulation
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def publish_map(self):
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.info.resolution = 0.05
        m.info.width, m.info.height = 170, 130
        m.info.origin.position.x, m.info.origin.position.y = -4.25, -3.25
        data = []
        for j in range(130):
            for i in range(170):
                x, y = -4.25 + i * 0.05, -3.25 + j * 0.05
                inside = ROOM[0] < x < ROOM[1] and ROOM[2] < y < ROOM[3]
                wall = (not inside and -4.1 < x < 4.1 and -3.1 < y < 3.1) or \
                    (1.0 < x < 1.8 and 0.8 < y < 1.4) or (-2.0 < x < -1.6 and -2.0 < y < -0.6)
                data.append(100 if wall else 0 if inside else -1)
        m.data = data
        self.map.publish(m)

    def step(self):
        dt, stamp = 0.05, self.get_clock().now().to_msg()
        if self.goal:
            gx, gy, gyaw = self.goal
            self.distance = math.hypot(gx - self.x, gy - self.y)
            far = self.distance > 0.03
            want = math.atan2(gy - self.y, gx - self.x) if far else gyaw
            err = math.atan2(math.sin(want - self.yaw), math.cos(want - self.yaw))
            self.w = max(-1.0, min(1.0, 2.5 * err))
            self.v = min(0.4, self.distance) if far and abs(err) < 0.3 else 0.0
            if not far and abs(err) < 0.03:
                self.goal, self.nav, self.v, self.w = None, 'SUCCEEDED', 0.0, 0.0
        elif self.now() - self.cmd_at > 0.5:
            self.v = self.w = 0.0
        self.yaw += self.w * dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        rates = [(self.v - self.w * SEP / 2) / R, (self.v + self.w * SEP / 2) / R]
        self.wheels = [a + r * dt for a, r in zip(self.wheels, rates)]

        j = JointState(name=['left_joint', 'right_joint'], position=self.wheels, velocity=rates)
        j.header.stamp = stamp
        self.joints.publish(j)
        o = Odometry()
        o.header.stamp, o.header.frame_id = stamp, 'odom'
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        quat(self.yaw, o.pose.pose.orientation)
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.w
        self.odom.publish(o)
        p = PoseStamped()
        p.header.stamp = stamp
        p.header.frame_id = 'map' if self.mode in ('MAPPING', 'LOCALIZATION', 'NAVIGATION') else 'odom'
        p.pose = o.pose.pose
        self.pose.publish(p)
        i = Imu()
        i.header.stamp = stamp
        i.linear_acceleration.x, i.linear_acceleration.z = 0.02, 9.81
        i.angular_velocity.z = self.w
        self.imu.publish(i)

    def ray(self, a):
        x, y = self.x + 0.24 * math.cos(self.yaw), self.y + 0.24 * math.sin(self.yaw)
        dx, dy = math.cos(self.yaw + a), math.sin(self.yaw + a)
        hits = [12.0]
        for wall, origin, direction in ((ROOM[0], x, dx), (ROOM[1], x, dx),
                                        (ROOM[2], y, dy), (ROOM[3], y, dy)):
            if abs(direction) > 1e-6 and (wall - origin) / direction > 0:
                hits.append((wall - origin) / direction)
        return min(hits)

    def slow(self):
        s = LaserScan(angle_min=-math.pi / 2, angle_max=math.pi / 2,
                      angle_increment=math.pi / 180, range_min=0.15, range_max=12.0)
        s.header.frame_id = 'lidar_link'
        s.ranges = [self.ray(-math.pi / 2 + k * math.pi / 180) for k in range(181)]
        self.scan.publish(s)
        self.battery.publish(BatteryState(voltage=25.4, percentage=0.95, location='simulated'))
        running = self.mode in ('LOCALIZATION', 'NAVIGATION')

        def say(pub, data):
            pub.publish(String(data=json.dumps(data)))

        say(self.p['state'], {'state': self.mode, 'active_map': self.map_name,
                              'is_emergency_stop': self.mode == 'EMERGENCY_STOP',
                              'active_processes': {'localization': running,
                                                   'navigation': self.mode == 'NAVIGATION'}})
        say(self.p['health'], {'overall': 'OK', 'components': {
            k: {'status': 'OK', 'message': 'MOCK data'}
            for k in ('lidar', 'imu', 'odometry', 'controller', 'tf')}})
        say(self.p['nav'], {'status': self.nav, 'target': self.target if self.goal else '',
                            'distance_remaining': round(self.distance, 2)})
        say(self.p['locations'], self.locations)
        say(self.p['maps'], self.maps)


def main():
    if os.environ.get('ROS_DOMAIN_ID') in (None, '', '0', '42'):
        sys.exit('Refusing to start: set ROS_DOMAIN_ID to a test domain such as 99.')
    rclpy.init()
    try:
        rclpy.spin(Mock())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
