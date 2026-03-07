#!/usr/bin/env python3
"""Launch file for Task 3 - TF Listener Node"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="tf_work",
            executable="tf_listener_node.py",
            name="tf_listener_node",
            output="screen"
        )
    ])
