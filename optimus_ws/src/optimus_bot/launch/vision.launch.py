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
Camera, hospital detector and dashboard link only: no motors or LiDAR.

    ros2 launch optimus_bot vision.launch.py                  # external USB camera
    ros2 launch optimus_bot vision.launch.py camera:=laptop   # built-in webcam

Do not run it next to bringup.launch.py (that one takes detector:=hospital).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('optimus_bot'), 'launch')
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='usb'),
        DeclareLaunchArgument('detector', default_value='hospital'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'camera.launch.py')),
            launch_arguments={'camera': LaunchConfiguration('camera'),
                              'detector': LaunchConfiguration('detector')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'rosbridge.launch.py'))),
        Node(package='optimus_bot', executable='camera_stream_node.py',
             name='camera_stream_node', output='screen'),
    ])
