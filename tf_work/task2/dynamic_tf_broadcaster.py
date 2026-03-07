#!/usr/bin/env python3
"""
Task 2: Multi-Robot Dynamic TF Broadcaster
TF 树结构 (更正后):
world -> odom -> base_link -> base_footprint
                              -> arm_base -> arm_joint1 -> arm_joint2 -> gripper

注意:
- base_footprint 和 arm_base 都直接挂载在 base_link 上
- arm_base 和 arm_joint1 位置视为重合
- arm_joint1 到 arm_joint2 长度为 0.514m
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class DynamicTFBroadcaster(Node):
    def __init__(self):
        super().__init__("dynamic_tf_broadcaster")
        self.br = TransformBroadcaster(self)
        
        # Robot configurations: (initial_x, initial_y, z, radius, angular_velocity)
        self.robots = {
            "robot_0": {"x0": 1.0, "y0": 9.0, "z0": 1.0, "radius": 2.0, "omega": 0.5},
            "robot_1": {"x0": 9.0, "y0": 8.0, "z0": 1.0, "radius": 1.5, "omega": 0.3},
            "robot_2": {"x0": 0.0, "y0": 0.0, "z0": 1.0, "radius": 2.5, "omega": 0.7},
        }
        
        self.start_time = self.get_clock().now()
        self.timer = self.create_timer(0.05, self.timer_callback)
        
        self.get_logger().info("Dynamic TF broadcaster started for 3 robots")

    def timer_callback(self):
        current_time = self.get_clock().now()
        elapsed = (current_time - self.start_time).nanoseconds / 1e9
        
        transforms = []
        
        for robot_name, config in self.robots.items():
            ns = robot_name
            
            # Calculate circular motion position
            angle = config["omega"] * elapsed
            x = config["x0"] + config["radius"] * math.cos(angle)
            y = config["y0"] + config["radius"] * math.sin(angle)
            z = config["z0"]
            
            # Calculate orientation (face direction of motion)
            yaw = angle + math.pi / 2
            
            # world -> odom (moving with robot)
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = "world"
            t.child_frame_id = f"{ns}/odom"
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.translation.z = 0.0
            t.transform.rotation = self._quaternion_from_euler(0.0, 0.0, yaw)
            transforms.append(t)
            
            # odom -> base_link
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = f"{ns}/odom"
            t.child_frame_id = f"{ns}/base_link"
            t.transform.translation.x = 0.0
            t.transform.translation.y = 0.0
            t.transform.translation.z = config["z0"]
            t.transform.rotation.w = 1.0
            transforms.append(t)
            
            # base_link -> base_footprint
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = f"{ns}/base_link"
            t.child_frame_id = f"{ns}/base_footprint"
            t.transform.translation.x = 0.0
            t.transform.translation.y = 0.0
            t.transform.translation.z = 0.0
            t.transform.rotation.w = 1.0
            transforms.append(t)
            
            # base_link -> arm_base (offset: 0.1, 0, 0.2)
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = f"{ns}/base_link"
            t.child_frame_id = f"{ns}/arm_base"
            t.transform.translation.x = 0.1
            t.transform.translation.y = 0.0
            t.transform.translation.z = 0.2
            t.transform.rotation.w = 1.0
            transforms.append(t)
            
            # arm_base -> arm_joint1 (位置重合，无偏移)
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = f"{ns}/arm_base"
            t.child_frame_id = f"{ns}/arm_joint1"
            t.transform.translation.x = 0.0
            t.transform.translation.y = 0.0
            t.transform.translation.z = 0.0
            t.transform.rotation.w = 1.0
            transforms.append(t)
            
            # arm_joint1 -> arm_joint2 (长度：0.514m)
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = f"{ns}/arm_joint1"
            t.child_frame_id = f"{ns}/arm_joint2"
            t.transform.translation.x = 0.514
            t.transform.translation.y = 0.0
            t.transform.translation.z = 0.0
            t.transform.rotation.w = 1.0
            transforms.append(t)
            
            # arm_joint2 -> gripper
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = f"{ns}/arm_joint2"
            t.child_frame_id = f"{ns}/gripper"
            t.transform.translation.x = 0.05
            t.transform.translation.y = 0.0
            t.transform.translation.z = 0.0
            t.transform.rotation.w = 1.0
            transforms.append(t)
        
        self.br.sendTransform(transforms)

    def _quaternion_from_euler(self, roll, pitch, yaw):
        """Convert Euler angles to quaternion."""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q = TransformStamped().transform.rotation
        q.w = cr * cp * cy + sr * sp * sy
        q.x = sr * cp * cy - cr * sp * sy
        q.y = cr * sp * cy + sr * cp * sy
        q.z = cr * cp * sy - sr * sp * cy
        return q


def main(args=None):
    rclpy.init(args=args)
    node = DynamicTFBroadcaster()
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
