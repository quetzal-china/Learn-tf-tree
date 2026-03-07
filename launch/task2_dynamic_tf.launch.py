#!/usr/bin/env python3
"""Launch file for Task 2 - Dynamic TF Broadcaster for 3 robots"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="tf_work",
            executable="dynamic_tf_broadcaster.py",
            name="dynamic_tf_broadcaster",
            output="screen"
        )
    ])
