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
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('rosbot_mavlink_bridge')
    cfg = os.path.join(pkg, 'config', 'rosbot.yaml')
    ns = LaunchConfiguration('namespace')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        # SHA-256 of the release image the driver ships; '' skips the check.
        DeclareLaunchArgument('expected_firmware_sha256', default_value=''),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttySERIAL'),
        DeclareLaunchArgument('serial_baudrate', default_value='921600'),
        Node(
            # Note: no `name=` override — bridge_node sets it to 'rosbot_mcu'
            # (the MCU node name rosbot_ros expects).
            package='rosbot_mavlink_bridge',
            executable='bridge_node',
            # serial_port/serial_baudrate override cfg so the platform-specific
            # port forwarded by mavlink.launch.py (e.g. /dev/ttyAMA0 on RPi)
            # reaches the node — cfg carries only a fallback default.
            parameters=[cfg, {
                'ros_namespace': ns,
                'expected_firmware_sha256': LaunchConfiguration('expected_firmware_sha256'),
                'serial_port': LaunchConfiguration('serial_port'),
                'serial_baudrate': ParameterValue(
                    LaunchConfiguration('serial_baudrate'), value_type=int
                ),
            }],
            output='screen',
            emulate_tty=True,
            respawn=True,
            respawn_delay=5.0,
        ),
    ])
