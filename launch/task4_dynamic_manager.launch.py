#!/usr/bin/env python3
"""Launch file for Task 4 - Dynamic TF Manager"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="tf_work",
            executable="dynamic_tf_manager.py",
            name="dynamic_tf_manager",
            output="screen"
        )
    ])
