# SPDX-FileCopyrightText: 2026 Yuzuki KUMITA
# SPDX-License-Identifier: BSD-3-Clause

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Launch the multi-sensor Kalman filter node."""
    return LaunchDescription([
        Node(
            package='multi_sensor_kf',
            executable='sensor_fusion_node',
            name='sensor_fusion_node',
            parameters=[{
                'q': 0.01,
                'r_a': 1.0,
                'r_b': 0.2,
            }],
            output='screen',
        )
    ])
