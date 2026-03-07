#!/usr/bin/env python3
## @file dynamic_tf_manager.py
## @brief Dynamic TF tree manager
## @details Manages grasp/release operations between robots, dynamically switches TF parent-child relationships
## @author liuyuxin
## @date 2026-03-07

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformBroadcaster
from tf2_py import ExtrapolationException, LookupException


## @class DynamicTfManager
## @brief Dynamic TF manager class
## @details Handles robot grasp/release commands, maintains dynamic TF tree structure
class DynamicTfManager(Node):

    ## Constructor
    # @details Initializes TF buffer, broadcaster, subscriber and timer
    def __init__(self):
        super().__init__("dynamic_tf_manager")

        self.tfBuffer = Buffer()
        self.tfListener = TransformListener(self.tfBuffer, self)
        self.br = TransformBroadcaster(self)

        # Robot list
        self.robots = ["robot_0", "robot_1", "robot_2"]

        # Grasp relationship dictionary: key=grasped robot, value=grasping robot
        # Example: {"robot_1": "robot_0"} means robot_0 is grasping robot_1
        self.graspRelations = {}
        # Why use dictionary instead of list?
        # Dictionary allows quick lookup of whether a robot is grasped and by whom

        # Subscribe to grasp command topic
        self.sub = self.create_subscription(
            String,
            "grasp_command",
            self.commandCallback,
            10
        )

        # Timer: publish TF every 50ms
        self.timer = self.create_timer(0.05, self.timerCallback)

        self.get_logger().info("Dynamic TF Manager started")

    ## Command callback function
    # @param msg Command message, format: "grasp robot_0 robot_1" or "release robot_0 robot_1"
    def commandCallback(self, msg):
        parts = msg.data.strip().split()
        if len(parts) != 3:
            self.get_logger().error("Invalid command format: " + msg.data)
            return

        command = parts[0]
        robotA = parts[1]
        robotB = parts[2]

        if command == "grasp":
            self.handleGrasp(robotA, robotB)
        elif command == "release":
            self.handleRelease(robotA, robotB)
        else:
            self.get_logger().error("Unknown command: " + command)

    ## Handle grasp command
    # @param robotA Grasping robot
    # @param robotB Grasped robot
    # @details Checks validity and records grasp relationship
    def handleGrasp(self, robotA, robotB):
        self.get_logger().info("Grasp command: " + robotA + " grasping " + robotB)

        # Check 1: Is robotB already grasped?
        if robotB in self.graspRelations.values():
            self.get_logger().error(robotB + " is already grasped!")
            return

        # Check 2: Is robotA already grasping another robot?
        if robotA in self.graspRelations:
            self.get_logger().error(robotA + " is already grasping something!")
            return

        # Check 3: Cannot grasp itself
        if robotA == robotB:
            self.get_logger().error("Robot cannot grasp itself!")
            return

        # Check 4: Would this create a cycle?
        if self.wouldCreateCycle(robotA, robotB):
            self.get_logger().error("Grasp would create a cycle!")
            return

        # Record grasp relationship
        self.graspRelations[robotB] = robotA
        self.get_logger().info("Successfully recorded: " + robotB + " is now grasped by " + robotA)
        # Grasp logic requires careful consideration of various edge cases

    ## Handle release command
    # @param robotA Grasping robot
    # @param robotB Grasped robot
    def handleRelease(self, robotA, robotB):
        self.get_logger().info("Release command: " + robotA + " releasing " + robotB)

        # Check: Is robotB being grasped?
        if robotB not in self.graspRelations:
            self.get_logger().error(robotB + " is not being grasped!")
            return

        # Check: Is robotA grasping robotB?
        if self.graspRelations[robotB] != robotA:
            self.get_logger().error(robotB + " is not grasped by " + robotA + "!")
            return

        # Delete grasp relationship
        del self.graspRelations[robotB]
        self.get_logger().info("Released: " + robotB)

    ## Check if cycle would be created
    # @param robotA Grasping robot
    # @param robotB Grasped robot
    # @return True if cycle would be created, False otherwise
    # @details Uses traversal method to check for cycles
    def wouldCreateCycle(self, robotA, robotB):
        visited = set()
        current = robotA

        # Traverse upward from robotA
        while current:
            if current == robotB:
                return True  # Cycle detected
            if current in visited:
                return True  # Prevent infinite loop
            visited.add(current)
            current = self.graspRelations.get(current)

        # Check subtree of robotB
        if robotB in self.graspRelations:
            child = robotB
            while child:
                if child == robotA:
                    return True
                if child in visited:
                    return True
                visited.add(child)
                child = self.graspRelations.get(child)

        return False
        # How does this algorithm work?
        # Similar to cycle detection in linked list, need to draw diagram to understand

    ## Timer callback function
    # @details Publishes TF transforms for all robots
    def timerCallback(self):
        currentTime = self.get_clock().now()
        transformList = []

        for robot in self.robots:
            ns = robot

            # Skip if this robot is grasping another (handled by child)
            if robot in self.graspRelations:
                continue

            # Find parent
            parent = self.graspRelations.get(robot)
            if parent:
                parentFrame = parent + "/gripper"
            else:
                parentFrame = "world"
            # Per update notice, task 4 can ignore odom

            try:
                if parent:
                    # Query transform of grasped robot
                    transform = self.tfBuffer.lookup_transform(
                        parentFrame,
                        ns + "/base_link",
                        currentTime.to_msg(),
                        timeout=Duration(seconds=1)
                    )
                    transform.header.frame_id = parentFrame
                    transformList.append(transform)
                else:
                    # Publish transform for free robot (simplified, fixed at origin)
                    t = TransformStamped()
                    t.header.stamp = currentTime.to_msg()
                    t.header.frame_id = "world"
                    t.child_frame_id = ns + "/base_link"
                    t.transform.translation.x = 0.0
                    t.transform.translation.y = 0.0
                    t.transform.translation.z = 0.0
                    t.transform.rotation.w = 1.0
                    transformList.append(t)

            except (LookupException, ExtrapolationException):
                pass

        if transformList:
            self.br.sendTransform(transformList)


## Main function
def main(args=None):
    rclpy.init(args=args)
    node = DynamicTfManager()
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
