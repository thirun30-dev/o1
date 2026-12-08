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

"""MPU9250 on the Raspberry Pi I2C pins. Run this on the Pi."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('optimus_bot'), 'config', 'pi_imu.yaml')
    return LaunchDescription([
        Node(
            package='optimus_bot',
            executable='pi_imu_node.py',
            name='optimus_pi_imu',
            output='screen',
            parameters=[params],
        )
    ])
