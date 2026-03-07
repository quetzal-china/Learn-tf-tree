#!/usr/bin/env python3
"""
Task 1: Static TF Tree Broadcaster
TF 树结构 (更正后):
world -> odom -> base_link -> base_footprint
                              -> arm_base -> arm_joint1 -> arm_joint2 -> gripper

注意:
- base_footprint 和 arm_base 都直接挂载在 base_link 上
- arm_base 和 arm_joint1 位置视为重合
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


class StaticTFBroadcaster(Node):
    def __init__(self, robot_namespace="robot_0"):
        super().__init__("static_tf_broadcaster", namespace=robot_namespace)
        self.ns = robot_namespace
        self.br = StaticTransformBroadcaster(self)
        self.publish_transforms()

    def publish_transforms(self):
        transforms = []

        # world -> odom
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "world"
        t.child_frame_id = f"{self.ns}/odom"
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0
        transforms.append(t)

        # odom -> base_link
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = f"{self.ns}/odom"
        t.child_frame_id = f"{self.ns}/base_link"
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0
        transforms.append(t)

        # base_link -> base_footprint (投影到地面，z=0)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = f"{self.ns}/base_link"
        t.child_frame_id = f"{self.ns}/base_footprint"
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0
        transforms.append(t)

        # base_link -> arm_base (offset: 0.1, 0, 0.2)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = f"{self.ns}/base_link"
        t.child_frame_id = f"{self.ns}/arm_base"
        t.transform.translation.x = 0.1
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.2
        t.transform.rotation.w = 1.0
        transforms.append(t)

        # arm_base -> arm_joint1 (位置重合，无偏移)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = f"{self.ns}/arm_base"
        t.child_frame_id = f"{self.ns}/arm_joint1"
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0
        transforms.append(t)

        # arm_joint1 -> arm_joint2 (长度：0.514m)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = f"{self.ns}/arm_joint1"
        t.child_frame_id = f"{self.ns}/arm_joint2"
        t.transform.translation.x = 0.514
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0
        transforms.append(t)

        # arm_joint2 -> gripper
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = f"{self.ns}/arm_joint2"
        t.child_frame_id = f"{self.ns}/gripper"
        t.transform.translation.x = 0.05
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0
        transforms.append(t)

        self.br.sendTransform(transforms)
        self.get_logger().info(f"Published static TF tree for {self.ns}")


def main(args=None):
    rclpy.init(args=args)
    robot_ns = "robot_0"
    node = StaticTFBroadcaster(robot_ns)
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
