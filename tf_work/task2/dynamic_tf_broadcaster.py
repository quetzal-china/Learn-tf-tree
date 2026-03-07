#!/usr/bin/env python3
## @file dynamic_tf_broadcaster.py
## @brief Multi-robot dynamic TF coordinate transformation broadcaster
## @details Publishes dynamic TF trees for 3 robots moving in circular trajectories
## @author liuyuxin
## @date 2026-03-07

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


## @class DynamicTfBroadcaster
## @brief Dynamic TF broadcaster class
## @details Publishes dynamic coordinate transforms for multiple robots simulating circular motion
class DynamicTfBroadcaster(Node):

    ## Constructor
    # @details Initializes configuration parameters for 3 robots and timer
    def __init__(self):
        super().__init__("dynamic_tf_broadcaster")
        self.dynamicBr = TransformBroadcaster(self)
        # Why use TransformBroadcaster instead of StaticTransformBroadcaster?
        # Robot positions change, need to continuously publish updated transforms

        # Robot configuration dictionary
        # Each robot contains: initial position (x0,y0,z0), radius, angular velocity
        self.robots = {
            "robot_0": {
                "x0": 1.0,   # Required: initial x=1
                "y0": 9.0,   # Required: initial y=9
                "z0": 1.0,   # Required: z=1
                "radius": 2.0,
                "omega": 0.5  # Angular velocity 0.5 rad/s
            },
            "robot_1": {
                "x0": 9.0,   # Required: initial x=9
                "y0": 8.0,   # Required: initial y=8
                "z0": 1.0,
                "radius": 1.5,
                "omega": 0.3  # Different angular velocity
            },
            "robot_2": {
                "x0": 0.0,   # Required: initial x=0
                "y0": 0.0,   # Required: initial y=0
                "z0": 1.0,
                "radius": 2.5,
                "omega": 0.7  # Different angular velocity
            }
        }
        # Using dictionary for configuration makes it easy to add more robots

        self.startTime = self.get_clock().now()
        # Timer: publish every 50ms (20Hz)
        self.timer = self.create_timer(0.05, self.timerCallback)

        self.get_logger().info("Dynamic TF broadcaster started for 3 robots")

    ## Timer callback function
    # @details Calculates robot positions and publishes TF transforms
    def timerCallback(self):
        currentTime = self.get_clock().now()
        # Calculate elapsed time in seconds
        elapsed = (currentTime - self.startTime).nanoseconds / 1e9

        transformList = []

        # Iterate through all robots
        for robotName in self.robots:
            config = self.robots[robotName]
            ns = robotName

            # Calculate circular trajectory position
            # Formula: x = x0 + r*cos(omega*t), y = y0 + r*sin(omega*t)
            angle = config["omega"] * elapsed
            x = config["x0"] + config["radius"] * math.cos(angle)
            y = config["y0"] + config["radius"] * math.sin(angle)
            z = config["z0"]
            # How does cos and sin achieve circular motion?
            # This is parametric equation, need to review high school math

            # Calculate robot orientation (facing direction of motion)
            yaw = angle + math.pi / 2
            # Why add pi/2?
            # Initial angle is along x-axis, need to rotate 90 degrees to face tangent direction

            # ========== world -> odom ==========
            trans1 = TransformStamped()
            trans1.header.stamp = currentTime.to_msg()
            trans1.header.frame_id = "world"
            trans1.child_frame_id = ns + "/odom"
            trans1.transform.translation.x = x
            trans1.transform.translation.y = y
            trans1.transform.translation.z = 0.0
            trans1.transform.rotation = self.quaternionFromEuler(0.0, 0.0, yaw)
            transformList.append(trans1)

            # ========== odom -> base_link ==========
            trans2 = TransformStamped()
            trans2.header.stamp = currentTime.to_msg()
            trans2.header.frame_id = ns + "/odom"
            trans2.child_frame_id = ns + "/base_link"
            trans2.transform.translation.x = 0.0
            trans2.transform.translation.y = 0.0
            trans2.transform.translation.z = config["z0"]
            trans2.transform.rotation.w = 1.0
            transformList.append(trans2)

            # ========== base_link -> base_footprint ==========
            trans3 = TransformStamped()
            trans3.header.stamp = currentTime.to_msg()
            trans3.header.frame_id = ns + "/base_link"
            trans3.child_frame_id = ns + "/base_footprint"
            trans3.transform.translation.x = 0.0
            trans3.transform.translation.y = 0.0
            trans3.transform.translation.z = 0.0
            trans3.transform.rotation.w = 1.0
            transformList.append(trans3)

            # ========== base_link -> arm_base ==========
            trans4 = TransformStamped()
            trans4.header.stamp = currentTime.to_msg()
            trans4.header.frame_id = ns + "/base_link"
            trans4.child_frame_id = ns + "/arm_base"
            trans4.transform.translation.x = 0.1
            trans4.transform.translation.y = 0.0
            trans4.transform.translation.z = 0.2
            trans4.transform.rotation.w = 1.0
            transformList.append(trans4)

            # ========== arm_base -> arm_joint1 ==========
            trans5 = TransformStamped()
            trans5.header.stamp = currentTime.to_msg()
            trans5.header.frame_id = ns + "/arm_base"
            trans5.child_frame_id = ns + "/arm_joint1"
            trans5.transform.translation.x = 0.0
            trans5.transform.translation.y = 0.0
            trans5.transform.translation.z = 0.0
            trans5.transform.rotation.w = 1.0
            transformList.append(trans5)

            # ========== arm_joint1 -> arm_joint2 ==========
            trans6 = TransformStamped()
            trans6.header.stamp = currentTime.to_msg()
            trans6.header.frame_id = ns + "/arm_joint1"
            trans6.child_frame_id = ns + "/arm_joint2"
            trans6.transform.translation.x = 0.514
            trans6.transform.translation.y = 0.0
            trans6.transform.translation.z = 0.0
            trans6.transform.rotation.w = 1.0
            transformList.append(trans6)

            # ========== arm_joint2 -> gripper ==========
            trans7 = TransformStamped()
            trans7.header.stamp = currentTime.to_msg()
            trans7.header.frame_id = ns + "/arm_joint2"
            trans7.child_frame_id = ns + "/gripper"
            trans7.transform.translation.x = 0.05
            trans7.transform.translation.y = 0.0
            trans7.transform.translation.z = 0.0
            trans7.transform.rotation.w = 1.0
            transformList.append(trans7)

        # Publish all transforms
        self.dynamicBr.sendTransform(transformList)

    ## Convert Euler angles to quaternion
    # @param roll Roll angle in radians
    # @param pitch Pitch angle in radians
    # @param yaw Yaw angle in radians
    # @return Quaternion object
    # @details Converts Euler angles to quaternion for robot orientation
    def quaternionFromEuler(self, roll, pitch, yaw):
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
        # Where does this formula come from?
        # Quaternion conversion formula, need to research, using as black box for now
        return q


## Main function
def main(args=None):
    rclpy.init(args=args)
    node = DynamicTfBroadcaster()
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
