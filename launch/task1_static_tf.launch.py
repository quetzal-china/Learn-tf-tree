#!/usr/bin/env python3
"""Launch file for Task 1 - Static TF Broadcaster"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="tf_work",
            executable="static_tf_broadcaster.py",
            name="static_tf_broadcaster",
            namespace="robot_0",
            output="screen",
            parameters=[{"robot_namespace": "robot_0"}]
        )
    ])
