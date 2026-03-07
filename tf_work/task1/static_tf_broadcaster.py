#!/usr/bin/env python3
## @file static_tf_broadcaster.py
# @brief 静态 TF 坐标变换广播器
# @details 发布机器人的静态 TF 树结构
# @author liuyuxin
# @date 2026-03-07

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


## @class StaticTfBroadcaster
# @brief 静态 TF 广播器类
# @details 用于发布机器人各个坐标系之间的静态变换关系
class StaticTfBroadcaster(Node):

    ## 构造函数
    # @param robotNamespace 机器人命名空间，默认为"robot_0"
    def __init__(self, robotNamespace="robot_0"):
        super().__init__("static_tf_broadcaster", namespace=robotNamespace)
        self.robotNs = robotNamespace  # 存储命名空间
        self.staticBr = StaticTransformBroadcaster(self)  # 静态变换广播器
        # 疑问：这里为什么要用 StaticTransformBroadcaster 而不是普通的 TransformBroadcaster？
        # 心得：StaticTransformBroadcaster 只需要发布一次，普通广播器需要持续发布
        self.publishTransforms()

    ## 发布所有静态坐标变换
    # @details 构建完整的 TF 树：world->odom->base_link->(base_footprint, arm_base->...)
    def publishTransforms(self):
        transformList = []  # 存储所有变换的列表
        # 心得：使用列表一次性发布所有变换，效率更高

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
        # 疑问：为什么 odom 和 world 要分开？直接用一个不行吗？
        # 心得：odom 是里程计坐标系，会有漂移，world 是世界坐标系，是固定的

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
        # 疑问：base_footprint 和 base_link 有什么区别？
        # 心得：base_footprint 是 base_link 在地面的投影，z 坐标为 0，用于平面导航
        trans3.transform.rotation.w = 1.0
        transformList.append(trans3)

        # ========== base_link -> arm_base ==========
        trans4 = TransformStamped()
        trans4.header.stamp = self.get_clock().now().to_msg()
        trans4.header.frame_id = self.robotNs + "/base_link"
        trans4.child_frame_id = self.robotNs + "/arm_base"
        trans4.transform.translation.x = 0.1  # 题目要求：x 偏移 0.1
        trans4.transform.translation.y = 0.0
        trans4.transform.translation.z = 0.2  # 题目要求：z 偏移 0.2
        trans4.transform.rotation.w = 1.0
        transformList.append(trans4)
        # 注意：arm_base 和 base_footprint 都挂载在 base_link 上

        # ========== arm_base -> arm_joint1 ==========
        trans5 = TransformStamped()
        trans5.header.stamp = self.get_clock().now().to_msg()
        trans5.header.frame_id = self.robotNs + "/arm_base"
        trans5.child_frame_id = self.robotNs + "/arm_joint1"
        trans5.transform.translation.x = 0.0  # 题目更正：视为重合
        trans5.transform.translation.y = 0.0
        trans5.transform.translation.z = 0.0
        trans5.transform.rotation.w = 1.0
        transformList.append(trans5)
        # 疑问：为什么 arm_base 和 arm_joint1 要视为重合？
        # 心得：可能是简化模型，实际中 joint1 就是臂的起点

        # ========== arm_joint1 -> arm_joint2 ==========
        trans6 = TransformStamped()
        trans6.header.stamp = self.get_clock().now().to_msg()
        trans6.header.frame_id = self.robotNs + "/arm_joint1"
        trans6.child_frame_id = self.robotNs + "/arm_joint2"
        trans6.transform.translation.x = 0.514  # 题目要求：长度 0.514m
        trans6.transform.translation.y = 0.0
        trans6.transform.translation.z = 0.0
        trans6.transform.rotation.w = 1.0
        transformList.append(trans6)
        # 心得：这里假设机械臂是沿 x 轴延伸的

        # ========== arm_joint2 -> gripper ==========
        trans7 = TransformStamped()
        trans7.header.stamp = self.get_clock().now().to_msg()
        trans7.header.frame_id = self.robotNs + "/arm_joint2"
        trans7.child_frame_id = self.robotNs + "/gripper"
        trans7.transform.translation.x = 0.05  # 估计值
        trans7.transform.translation.y = 0.0
        trans7.transform.translation.z = 0.0
        trans7.transform.rotation.w = 1.0
        transformList.append(trans7)

        # 一次性发送所有变换
        self.staticBr.sendTransform(transformList)
        self.get_logger().info("Published static TF tree for " + self.robotNs)
        # 心得：日志输出很重要，可以确认节点是否正常工作


## 主函数
# @details 初始化 ROS2 节点并运行
def main(args=None):
    rclpy.init(args=args)
    robotNs = "robot_0"
    node = StaticTfBroadcaster(robotNs)
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
