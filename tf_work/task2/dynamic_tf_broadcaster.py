#!/usr/bin/env python3
## @file dynamic_tf_broadcaster.py
# @brief 多机器人动态 TF 坐标变换广播器
# @details 发布 3 个机器人的动态 TF 树，每个机器人在圆形轨迹上运动
# @author liuyuxin
# @date 2026-03-07

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


## @class DynamicTfBroadcaster
# @brief 动态 TF 广播器类
# @details 用于发布多个机器人的动态坐标变换，模拟机器人在圆形轨迹上运动
class DynamicTfBroadcaster(Node):

    ## 构造函数
    # @details 初始化 3 个机器人的配置参数和定时器
    def __init__(self):
        super().__init__("dynamic_tf_broadcaster")
        self.dynamicBr = TransformBroadcaster(self)
        # 疑问：为什么这里用 TransformBroadcaster 而不是 StaticTransformBroadcaster？
        # 心得：因为机器人位置在变化，需要持续发布更新后的变换

        # 机器人配置字典
        # 每个机器人包含：初始位置 (x0,y0,z0)、圆周运动半径、角速度
        self.robots = {
            "robot_0": {
                "x0": 1.0,   # 题目要求：初始 x=1
                "y0": 9.0,   # 题目要求：初始 y=9
                "z0": 1.0,   # 题目要求：z=1
                "radius": 2.0,
                "omega": 0.5  # 角速度 0.5 rad/s
            },
            "robot_1": {
                "x0": 9.0,   # 题目要求：初始 x=9
                "y0": 8.0,   # 题目要求：初始 y=8
                "z0": 1.0,
                "radius": 1.5,
                "omega": 0.3  # 不同的角速度
            },
            "robot_2": {
                "x0": 0.0,   # 题目要求：初始 x=0
                "y0": 0.0,   # 题目要求：初始 y=0
                "z0": 1.0,
                "radius": 2.5,
                "omega": 0.7  # 不同的角速度
            }
        }
        # 心得：使用字典存储配置，方便扩展更多机器人

        self.startTime = self.get_clock().now()
        # 定时器：50ms 发布一次（20Hz）
        self.timer = self.create_timer(0.05, self.timerCallback)

        self.get_logger().info("Dynamic TF broadcaster started for 3 robots")

    ## 定时器回调函数
    # @details 计算机器人当前位置并发布 TF 变换
    def timerCallback(self):
        currentTime = self.get_clock().now()
        # 计算经过的时间（秒）
        elapsed = (currentTime - self.startTime).nanoseconds / 1e9

        transformList = []

        # 遍历所有机器人
        for robotName in self.robots:
            config = self.robots[robotName]
            ns = robotName

            # 计算圆形轨迹位置
            # 公式：x = x0 + r*cos(omega*t), y = y0 + r*sin(omega*t)
            angle = config["omega"] * elapsed
            x = config["x0"] + config["radius"] * math.cos(angle)
            y = config["y0"] + config["radius"] * math.sin(angle)
            z = config["z0"]
            # 疑问：为什么用 cos 和 sin 就可以实现圆周运动？
            # 心得：这是参数方程，需要复习一下高中数学

            # 计算机器人朝向（面对运动方向）
            yaw = angle + math.pi / 2
            # 疑问：为什么要加 pi/2？
            # 心得：因为初始角度是沿 x 轴的，需要旋转 90 度面向切线方向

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

        # 发布所有变换
        self.dynamicBr.sendTransform(transformList)

    ## 欧拉角转四元数
    # @param roll 翻滚角（弧度）
    # @param pitch 俯仰角（弧度）
    # @param yaw 偏航角（弧度）
    # @return 四元数对象
    # @details 将欧拉角转换为四元数，用于表示机器人朝向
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
        # 疑问：这个公式是怎么来的？
        # 心得：四元数转换公式，需要查资料理解，暂时当黑盒使用
        return q


## 主函数
def main(args=None):
    rclpy.init(args=args)
    node = DynamicTfBroadcaster()
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
