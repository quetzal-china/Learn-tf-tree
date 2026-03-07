#!/usr/bin/env python3
"""
Task 3: TF Listener with Time Synchronization and Historical Query
Subscribes to /target_query topic and publishes results to /tf_query_result.
Supports historical queries within 5 seconds buffer.

Message format for /target_query (using std_msgs/String):
  "source_frame,target_frame,timestamp_sec,timestamp_nanosec"

Message format for /tf_query_result (using geometry_msgs/TransformStamped):
  Published on success, with header containing error info on failure
"""

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from builtin_interfaces.msg import Time as BuiltinTime
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String, Header
from tf2_ros import Buffer, TransformListener
from tf2_py import ExtrapolationException, LookupException, ConnectivityException


class TFListenerNode(Node):
    def __init__(self):
        super().__init__("tf_listener_node")
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.query_sub = self.create_subscription(
            String,
            "target_query",
            self.query_callback,
            10
        )
        
        self.result_pub = self.create_publisher(
            TransformStamped,
            "tf_query_result",
            10
        )
        
        self.get_logger().info("TF Listener Node started")

    def query_callback(self, msg):
        try:
            parts = msg.data.split(",")
            if len(parts) != 4:
                self._publish_error("Invalid format. Use: source_frame,target_frame,timestamp_sec,timestamp_nanosec")
                return
            
            source_frame = parts[0].strip()
            target_frame = parts[1].strip()
            timestamp_sec = int(parts[2].strip())
            timestamp_nanosec = int(parts[3].strip())
            
            query_time_ros = Time(seconds=timestamp_sec, nanoseconds=timestamp_nanosec)
            current_time = self.get_clock().now()
            
            if query_time_ros > current_time:
                self._publish_error(f"Query time is in the future. Current: {current_time}, Query: {query_time_ros}")
                return
            
            buffer_oldest = current_time - Duration(seconds=5)
            if query_time_ros < buffer_oldest:
                self._publish_error(f"Query time is older than buffer range. Oldest: {buffer_oldest}, Query: {query_time_ros}")
                return
            
            if self.tf_buffer.can_transform(
                target_frame,
                source_frame,
                query_time_ros.to_msg(),
                timeout=Duration(seconds=1)
            ):
                transform = self.tf_buffer.lookup_transform(
                    target_frame,
                    source_frame,
                    query_time_ros.to_msg(),
                    timeout=Duration(seconds=1)
                )
                self.result_pub.publish(transform)
                self.get_logger().info(f"Successfully queried: {source_frame} -> {target_frame}")
            else:
                self._publish_error(f"Cannot transform from {source_frame} to {target_frame}")
                
        except ExtrapolationException as e:
            self._publish_error(f"Extrapolation error: {str(e)}")
        except LookupException as e:
            self._publish_error(f"Lookup error - 坐标系不存在：{str(e)}")
        except ConnectivityException as e:
            self._publish_error(f"Connectivity error - TF 树断裂：{str(e)}")
        except Exception as e:
            self._publish_error(f"Unknown error: {str(e)}")

    def _publish_error(self, error_msg):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "error"
        t.child_frame_id = error_msg
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 0.0
        self.result_pub.publish(t)
        self.get_logger().error(error_msg)


def main(args=None):
    rclpy.init(args=args)
    node = TFListenerNode()
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
