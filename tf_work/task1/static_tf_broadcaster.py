#!/usr/bin/env python3
## @file static_tf_broadcaster.py
## @brief Static TF coordinate transformation broadcaster
## @details Publishes static TF tree structure for the robot
## @author liuyuxin
## @date 2026-03-07

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


## @class StaticTfBroadcaster
## @brief Static TF broadcaster class
## @details Publishes static transformation relationships between robot coordinate frames
class StaticTfBroadcaster(Node):

    ## Constructor
    # @param robotNamespace Robot namespace, default is "robot_0"
    def __init__(self, robotNamespace="robot_0"):
        super().__init__("static_tf_broadcaster", namespace=robotNamespace)
        self.robotNs = robotNamespace  # Store namespace
        self.staticBr = StaticTransformBroadcaster(self)  # Static transform broadcaster
        # Why use StaticTransformBroadcaster instead of regular TransformBroadcaster?
        # StaticTransformBroadcaster only needs to publish once, regular broadcaster needs continuous publishing
        self.publishTransforms()

    ## Publish all static coordinate transforms
    # @details Builds complete TF tree: world->odom->base_link->(base_footprint, arm_base->...)
    def publishTransforms(self):
        transformList = []  # List to store all transforms
        # Publishing all transforms at once using a list is more efficient

        # ========== world -> odom ==========
        trans1 = TransformStamped()
        trans1.header.stamp = self.get_clock().now().to_msg()
        trans1.header.frame_id = "world"
        trans1.child_frame_id = self.robotNs + "/odom"
        trans1.transform.translation.x = 0.0
        trans1.transform.translation.y = 0.0
        trans1.transform.translation.z = 0.0
        trans1.transform.rotation.w = 1.0
        transformList.append(trans1)
        # Why separate odom and world? Can't we use just one?
        # odom is odometry frame with drift, world is fixed world frame

        # ========== odom -> base_link ==========
        trans2 = TransformStamped()
        trans2.header.stamp = self.get_clock().now().to_msg()
        trans2.header.frame_id = self.robotNs + "/odom"
        trans2.child_frame_id = self.robotNs + "/base_link"
        trans2.transform.translation.x = 0.0
        trans2.transform.translation.y = 0.0
        trans2.transform.translation.z = 0.0
        trans2.transform.rotation.w = 1.0
        transformList.append(trans2)

        # ========== base_link -> base_footprint ==========
        trans3 = TransformStamped()
        trans3.header.stamp = self.get_clock().now().to_msg()
        trans3.header.frame_id = self.robotNs + "/base_link"
        trans3.child_frame_id = self.robotNs + "/base_footprint"
        trans3.transform.translation.x = 0.0
        trans3.transform.translation.y = 0.0
        trans3.transform.translation.z = 0.0
        # What's the difference between base_footprint and base_link?
        # base_footprint is projection of base_link on ground (z=0), used for planar navigation
        trans3.transform.rotation.w = 1.0
        transformList.append(trans3)

        # ========== base_link -> arm_base ==========
        trans4 = TransformStamped()
        trans4.header.stamp = self.get_clock().now().to_msg()
        trans4.header.frame_id = self.robotNs + "/base_link"
        trans4.child_frame_id = self.robotNs + "/arm_base"
        trans4.transform.translation.x = 0.1  # Required: x offset 0.1
        trans4.transform.translation.y = 0.0
        trans4.transform.translation.z = 0.2  # Required: z offset 0.2
        trans4.transform.rotation.w = 1.0
        transformList.append(trans4)
        # Note: arm_base and base_footprint both attach to base_link

        # ========== arm_base -> arm_joint1 ==========
        trans5 = TransformStamped()
        trans5.header.stamp = self.get_clock().now().to_msg()
        trans5.header.frame_id = self.robotNs + "/arm_base"
        trans5.child_frame_id = self.robotNs + "/arm_joint1"
        trans5.transform.translation.x = 0.0  # Updated: treat as coincident
        trans5.transform.translation.y = 0.0
        trans5.transform.translation.z = 0.0
        trans5.transform.rotation.w = 1.0
        transformList.append(trans5)
        # Why treat arm_base and arm_joint1 as coincident?
        # Probably simplified model, in reality joint1 is the arm starting point

        # ========== arm_joint1 -> arm_joint2 ==========
        trans6 = TransformStamped()
        trans6.header.stamp = self.get_clock().now().to_msg()
        trans6.header.frame_id = self.robotNs + "/arm_joint1"
        trans6.child_frame_id = self.robotNs + "/arm_joint2"
        trans6.transform.translation.x = 0.514  # Required: length 0.514m
        trans6.transform.translation.y = 0.0
        trans6.transform.translation.z = 0.0
        trans6.transform.rotation.w = 1.0
        transformList.append(trans6)
        # Assuming arm extends along x-axis

        # ========== arm_joint2 -> gripper ==========
        trans7 = TransformStamped()
        trans7.header.stamp = self.get_clock().now().to_msg()
        trans7.header.frame_id = self.robotNs + "/arm_joint2"
        trans7.child_frame_id = self.robotNs + "/gripper"
        trans7.transform.translation.x = 0.05  # Estimated value
        trans7.transform.translation.y = 0.0
        trans7.transform.translation.z = 0.0
        trans7.transform.rotation.w = 1.0
        transformList.append(trans7)

        # Send all transforms at once
        self.staticBr.sendTransform(transformList)
        self.get_logger().info("Published static TF tree for " + self.robotNs)
        # Log output is important to confirm node is working properly


## Main function
# @details Initializes ROS2 node and runs
def main(args=None):
    rclpy.init(args=args)
    robotNs = "robot_0"
    node = StaticTfBroadcaster(robotNs)
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
