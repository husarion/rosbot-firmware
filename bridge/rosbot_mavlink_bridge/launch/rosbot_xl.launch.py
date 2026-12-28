# Copyright 2026 Husarion S.A.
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

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('rosbot_mavlink_bridge')
    cfg = os.path.join(pkg, 'config', 'rosbot_xl.yaml')
    ns = LaunchConfiguration('namespace')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        # SHA-256 of the release image the driver ships; '' skips the check.
        DeclareLaunchArgument('expected_firmware_sha256', default_value=''),
        Node(
            # Note: no `name=` override — the bridge_node constructor sets
            # the node name to 'rosbot_mcu' (the MCU node name rosbot_ros
            # expects).
            package='rosbot_mavlink_bridge',
            executable='bridge_node',
            parameters=[cfg, {
                'ros_namespace': ns,
                'expected_firmware_sha256': LaunchConfiguration('expected_firmware_sha256'),
            }],
            output='screen',
            emulate_tty=True,
            respawn=True,
            respawn_delay=5.0,
        ),
    ])
