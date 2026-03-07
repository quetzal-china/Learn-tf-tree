#!/usr/bin/env python3
"""
Task 4: Dynamic TF Tree Manager (Optional)
简化版 TF 树结构 (根据更正通知):
world -> base_link -> base_footprint
                  -> arm_base -> arm_joint1 -> arm_joint2 -> gripper

注意:
- 根据更正通知，任务 4 可忽略 odom
- base_footprint 和 arm_base 都直接挂载在 base_link 上
- arm_base 和 arm_joint1 位置视为重合
"""

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformBroadcaster
from tf2_py import ExtrapolationException, LookupException
import math


class DynamicTFManager(Node):
    def __init__(self):
        super().__init__("dynamic_tf_manager")
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.br = TransformBroadcaster(self)
        
        self.robots = ["robot_0", "robot_1", "robot_2"]
        self.grasp_relations = {}
        
        self.sub = self.create_subscription(
            String,
            "grasp_command",
            self.command_callback,
            10
        )
        
        self.timer = self.create_timer(0.05, self.timer_callback)
        
        self.get_logger().info("Dynamic TF Manager started")

    def command_callback(self, msg):
        parts = msg.data.strip().split()
        if len(parts) != 3:
            self.get_logger().error(f"Invalid command format: {msg.data}")
            return
        
        command, robot_a, robot_b = parts
        
        if command == "grasp":
            self.handle_grasp(robot_a, robot_b)
        elif command == "release":
            self.handle_release(robot_a, robot_b)
        else:
            self.get_logger().error(f"Unknown command: {command}")

    def handle_grasp(self, robot_a, robot_b):
        self.get_logger().info(f"Grasp command: {robot_a} grasping {robot_b}")
        
        if robot_b in self.grasp_relations.values():
            self.get_logger().error(f"{robot_b} is already grasped!")
            return
        
        if robot_a in self.grasp_relations:
            self.get_logger().error(f"{robot_a} is already grasping something!")
            return
        
        if robot_a == robot_b:
            self.get_logger().error("Robot cannot grasp itself!")
            return
        
        if self.would_create_cycle(robot_a, robot_b):
            self.get_logger().error("Grasp would create a cycle!")
            return
        
        current_time = self.get_clock().now()
        
        try:
            transform = self.tf_buffer.lookup_transform(
                f"{robot_a}/gripper",
                f"{robot_b}/base_link",
                current_time.to_msg(),
                timeout=Duration(seconds=1)
            )
            
            self.grasp_relations[robot_b] = robot_a
            self.get_logger().info(f"Successfully recorded: {robot_b} is now grasped by {robot_a}")
            
        except (LookupException, ExtrapolationException) as e:
            self.get_logger().error(f"Transform lookup failed: {e}")

    def handle_release(self, robot_a, robot_b):
        self.get_logger().info(f"Release command: {robot_a} releasing {robot_b}")
        
        if robot_b not in self.grasp_relations:
            self.get_logger().error(f"{robot_b} is not being grasped!")
            return
        
        if self.grasp_relations[robot_b] != robot_a:
            self.get_logger().error(f"{robot_b} is not grasped by {robot_a}!")
            return
        
        del self.grasp_relations[robot_b]
        self.get_logger().info(f"Released: {robot_b}")

    def would_create_cycle(self, robot_a, robot_b):
        visited = set()
        current = robot_a
        
        while current:
            if current == robot_b:
                return True
            if current in visited:
                return True
            visited.add(current)
            current = self.grasp_relations.get(current)
        
        if robot_b in self.grasp_relations:
            child = robot_b
            while child:
                if child == robot_a:
                    return True
                if child in visited:
                    return True
                visited.add(child)
                child = self.grasp_relations.get(child)
        
        return False

    def timer_callback(self):
        current_time = self.get_clock().now()
        transforms = []
        
        for robot in self.robots:
            ns = robot
            
            if robot in self.grasp_relations:
                continue
            
            parent = self.grasp_relations.get(robot)
            if parent:
                parent_frame = f"{parent}/gripper"
            else:
                parent_frame = "world"
            
            try:
                if parent:
                    transform = self.tf_buffer.lookup_transform(
                        parent_frame,
                        f"{ns}/base_link",
                        current_time.to_msg(),
                        timeout=Duration(seconds=1)
                    )
                    transform.header.frame_id = parent_frame
                    transforms.append(transform)
                else:
                    t = TransformStamped()
                    t.header.stamp = current_time.to_msg()
                    t.header.frame_id = "world"
                    t.child_frame_id = f"{ns}/base_link"
                    t.transform.translation.x = 0.0
                    t.transform.translation.y = 0.0
                    t.transform.translation.z = 0.0
                    t.transform.rotation.w = 1.0
                    transforms.append(t)
                    
            except (LookupException, ExtrapolationException):
                pass
        
        if transforms:
            self.br.sendTransform(transforms)


def main(args=None):
    rclpy.init(args=args)
    node = DynamicTFManager()
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
