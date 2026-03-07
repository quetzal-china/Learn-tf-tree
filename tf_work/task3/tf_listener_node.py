#!/usr/bin/env python3
## @file tf_listener_node.py
# @brief TF 监听器节点
# @details 订阅查询请求，返回指定时间点的 TF 变换，支持历史查询
# @author liuyuxin
# @date 2026-03-07

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from tf2_py import ExtrapolationException, LookupException, ConnectivityException


## @class TfListenerNode
# @brief TF 监听器类
# @details 监听 TF 变换并响应查询请求，支持 5 秒内的历史查询
class TfListenerNode(Node):

    ## 构造函数
    # @details 初始化 TF 缓冲区、监听器、订阅者和发布者
    def __init__(self):
        super().__init__("tf_listener_node")

        # TF 缓冲区，用于存储历史变换
        self.tfBuffer = Buffer()
        # TF 监听器，用于订阅 TF 变换并存入缓冲区
        # 疑问：为什么需要 Buffer 和 Listener 两个对象？
        # 心得：Buffer 是数据存储，Listener 是订阅器，分开设计符合单一职责原则
        self.tfListener = TransformListener(self.tfBuffer, self)

        # 订阅查询请求话题
        self.querySub = self.create_subscription(
            String,
            "target_query",
            self.queryCallback,
            10
        )
        # 发布查询结果
        self.resultPub = self.create_publisher(
            TransformStamped,
            "tf_query_result",
            10
        )

        self.get_logger().info("TF Listener Node started")
        # 心得：日志可以帮助调试，确认节点是否正常启动

    ## 查询请求回调函数
    # @param msg 查询请求消息，格式："source_frame,target_frame,timestamp_sec,timestamp_nanosec"
    # @details 解析请求，查询 TF 变换，发布结果
    def queryCallback(self, msg):
        try:
            # 解析请求字符串
            parts = msg.data.split(",")
            if len(parts) != 4:
                self.publishError("Invalid format. Use: source_frame,target_frame,timestamp_sec,timestamp_nanosec")
                return

            sourceFrame = parts[0].strip()
            targetFrame = parts[1].strip()
            timestampSec = int(parts[2].strip())
            timestampNanosec = int(parts[3].strip())

            queryTime = Time(seconds=timestampSec, nanoseconds=timestampNanosec)
            currentTime = self.get_clock().now()

            # 检查 1：查询时间是否在未来
            if queryTime > currentTime:
                self.publishError("Query time is in the future. Current: " + str(currentTime) + ", Query: " + str(queryTime))
                return

            # 检查 2：查询时间是否超出缓存范围（5 秒）
            bufferOldest = currentTime - Duration(seconds=5)
            if queryTime < bufferOldest:
                self.publishError("Query time is older than buffer range. Oldest: " + str(bufferOldest) + ", Query: " + str(queryTime))
                return
            # 疑问：为什么缓存范围是 5 秒？可以改吗？
            # 心得：缓存时间越长占用内存越多，5 秒是默认值，可以根据需要调整

            # 执行 TF 查询
            if self.tfBuffer.can_transform(
                targetFrame,
                sourceFrame,
                queryTime.to_msg(),
                timeout=Duration(seconds=1)
            ):
                transform = self.tfBuffer.lookup_transform(
                    targetFrame,
                    sourceFrame,
                    queryTime.to_msg(),
                    timeout=Duration(seconds=1)
                )
                self.resultPub.publish(transform)
                self.get_logger().info("Successfully queried: " + sourceFrame + " -> " + targetFrame)
            else:
                self.publishError("Cannot transform from " + sourceFrame + " to " + targetFrame)

        except ExtrapolationException as e:
            # 外推异常：请求的时间超出可用数据范围
            self.publishError("Extrapolation error: " + str(e))
        except LookupException as e:
            # 查找异常：坐标系不存在
            self.publishError("Lookup error - coordinate system not exist: " + str(e))
        except ConnectivityException as e:
            # 连通性异常：TF 树断裂
            self.publishError("Connectivity error - TF tree broken: " + str(e))
        except Exception as e:
            # 其他未知异常
            self.publishError("Unknown error: " + str(e))
        # 心得：异常处理很重要，可以让使用者知道出了什么问题

    ## 发布错误信息
    # @param errorMsg 错误描述字符串
    # @details 将错误信息通过 TransformStamped 发布（复用消息类型）
    def publishError(self, errorMsg):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "error"
        t.child_frame_id = errorMsg  # 将错误信息放在 child_frame_id 中
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 0.0  # w=0 表示这是一个错误消息
        self.resultPub.publish(t)
        self.get_logger().error(errorMsg)
        # 疑问：为什么不单独定义一个错误消息类型？
        # 心得：可以定义，但为了简化就复用了 TransformStamped


## 主函数
def main(args=None):
    rclpy.init(args=args)
    node = TfListenerNode()
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
