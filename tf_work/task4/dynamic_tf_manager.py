#!/usr/bin/env python3
## @file dynamic_tf_manager.py
# @brief 动态 TF 树管理器
# @details 管理机器人之间的抓取/释放操作，动态切换 TF 父子关系
# @author liuyuxin
# @date 2026-03-07

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformBroadcaster
from tf2_py import ExtrapolationException, LookupException


## @class DynamicTfManager
# @brief 动态 TF 管理器类
# @details 处理机器人抓取/释放命令，维护动态 TF 树结构
class DynamicTfManager(Node):

    ## 构造函数
    # @details 初始化 TF 缓冲区、广播器、订阅者和定时器
    def __init__(self):
        super().__init__("dynamic_tf_manager")

        self.tfBuffer = Buffer()
        self.tfListener = TransformListener(self.tfBuffer, self)
        self.br = TransformBroadcaster(self)

        # 机器人列表
        self.robots = ["robot_0", "robot_1", "robot_2"]

        # 抓取关系字典：key=被抓取的机器人，value=抓取的机器人
        # 例如：{"robot_1": "robot_0"} 表示 robot_0 抓着 robot_1
        self.graspRelations = {}
        # 疑问：为什么用字典而不是列表？
        # 心得：字典可以快速查找某个机器人是否被抓，以及被谁抓取

        # 订阅抓取命令话题
        self.sub = self.create_subscription(
            String,
            "grasp_command",
            self.commandCallback,
            10
        )

        # 定时器：50ms 发布一次 TF
        self.timer = self.create_timer(0.05, self.timerCallback)

        self.get_logger().info("Dynamic TF Manager started")

    ## 命令回调函数
    # @param msg 命令消息，格式："grasp robot_0 robot_1" 或 "release robot_0 robot_1"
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

    ## 处理抓取命令
    # @param robotA 抓取的机器人
    # @param robotB 被抓取的机器人
    # @details 检查合法性并记录抓取关系
    def handleGrasp(self, robotA, robotB):
        self.get_logger().info("Grasp command: " + robotA + " grasping " + robotB)

        # 检查 1: robotB 是否已经被抓取
        if robotB in self.graspRelations.values():
            self.get_logger().error(robotB + " is already grasped!")
            return

        # 检查 2: robotA 是否已经在抓取别的机器人
        if robotA in self.graspRelations:
            self.get_logger().error(robotA + " is already grasping something!")
            return

        # 检查 3: 不能抓取自己
        if robotA == robotB:
            self.get_logger().error("Robot cannot grasp itself!")
            return

        # 检查 4: 是否会形成循环依赖
        if self.wouldCreateCycle(robotA, robotB):
            self.get_logger().error("Grasp would create a cycle!")
            return

        # 记录抓取关系
        self.graspRelations[robotB] = robotA
        self.get_logger().info("Successfully recorded: " + robotB + " is now grasped by " + robotA)
        # 心得：抓取逻辑需要仔细考虑各种边界情况

    ## 处理释放命令
    # @param robotA 抓取的机器人
    # @param robotB 被抓取的机器人
    def handleRelease(self, robotA, robotB):
        self.get_logger().info("Release command: " + robotA + " releasing " + robotB)

        # 检查：robotB 是否被抓取
        if robotB not in self.graspRelations:
            self.get_logger().error(robotB + " is not being grasped!")
            return

        # 检查：是否是 robotA 抓着 robotB
        if self.graspRelations[robotB] != robotA:
            self.get_logger().error(robotB + " is not grasped by " + robotA + "!")
            return

        # 删除抓取关系
        del self.graspRelations[robotB]
        self.get_logger().info("Released: " + robotB)

    ## 检查是否会形成循环依赖
    # @param robotA 抓取的机器人
    # @param robotB 被抓取的机器人
    # @return 如果会形成循环返回 True，否则返回 False
    # @details 使用遍历法检查是否形成环路
    def wouldCreateCycle(self, robotA, robotB):
        visited = set()
        current = robotA

        # 从 robotA 向上遍历
        while current:
            if current == robotB:
                return True  # 形成环路
            if current in visited:
                return True  # 防止死循环
            visited.add(current)
            current = self.graspRelations.get(current)

        # 检查 robotB 的子树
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
        # 疑问：这个算法是怎么工作的？
        # 心得：类似于链表找环，需要画图理解

    ## 定时器回调函数
    # @details 发布所有机器人的 TF 变换
    def timerCallback(self):
        currentTime = self.get_clock().now()
        transformList = []

        for robot in self.robots:
            ns = robot

            # 如果这个机器人在抓取别的机器人，跳过（由子节点处理）
            if robot in self.graspRelations:
                continue

            # 查找父节点
            parent = self.graspRelations.get(robot)
            if parent:
                parentFrame = parent + "/gripper"
            else:
                parentFrame = "world"
            # 心得：根据更正通知，任务 4 可以忽略 odom

            try:
                if parent:
                    # 查询被抓取机器人的变换
                    transform = self.tfBuffer.lookup_transform(
                        parentFrame,
                        ns + "/base_link",
                        currentTime.to_msg(),
                        timeout=Duration(seconds=1)
                    )
                    transform.header.frame_id = parentFrame
                    transformList.append(transform)
                else:
                    # 发布自由机器人的变换（简化版，固定在原点）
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


## 主函数
def main(args=None):
    rclpy.init(args=args)
    node = DynamicTfManager()
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
