#!/usr/bin/env python3
## @file tf_listener_node.py
## @brief TF listener node
## @details Subscribes to query requests and returns TF transforms at specified timestamps, supports historical queries
## @author liuyuxin
## @date 2026-03-07

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from tf2_py import ExtrapolationException, LookupException, ConnectivityException


## @class TfListenerNode
## @brief TF listener class
## @details Listens to TF transforms and responds to query requests, supports historical queries within 5 seconds
class TfListenerNode(Node):

    ## Constructor
    # @details Initializes TF buffer, listener, subscriber and publisher
    def __init__(self):
        super().__init__("tf_listener_node")

        # TF buffer for storing historical transforms
        self.tfBuffer = Buffer()
        # TF listener subscribes to TF transforms and stores them in buffer
        # Why need both Buffer and Listener?
        # Buffer is for data storage, Listener is subscriber, separation follows single responsibility principle
        self.tfListener = TransformListener(self.tfBuffer, self)

        # Subscribe to query request topic
        self.querySub = self.create_subscription(
            String,
            "target_query",
            self.queryCallback,
            10
        )
        # Publish query results
        self.resultPub = self.create_publisher(
            TransformStamped,
            "tf_query_result",
            10
        )

        self.get_logger().info("TF Listener Node started")
        # Logging helps with debugging and confirming node startup

    ## Query request callback function
    # @param msg Query request message, format: "source_frame,target_frame,timestamp_sec,timestamp_nanosec"
    # @details Parses request, queries TF transform, publishes result
    def queryCallback(self, msg):
        try:
            # Parse request string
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

            # Check 1: Is query time in the future?
            if queryTime > currentTime:
                self.publishError("Query time is in the future. Current: " + str(currentTime) + ", Query: " + str(queryTime))
                return

            # Check 2: Is query time outside buffer range (5 seconds)?
            bufferOldest = currentTime - Duration(seconds=5)
            if queryTime < bufferOldest:
                self.publishError("Query time is older than buffer range. Oldest: " + str(bufferOldest) + ", Query: " + str(queryTime))
                return
            # Why is buffer range 5 seconds? Can it be changed?
            # Longer buffer uses more memory, 5 seconds is default, can be adjusted as needed

            # Execute TF query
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
            # Extrapolation exception: requested time outside available data range
            self.publishError("Extrapolation error: " + str(e))
        except LookupException as e:
            # Lookup exception: coordinate frame does not exist
            self.publishError("Lookup error - coordinate system not exist: " + str(e))
        except ConnectivityException as e:
            # Connectivity exception: TF tree is broken
            self.publishError("Connectivity error - TF tree broken: " + str(e))
        except Exception as e:
            # Other unknown exceptions
            self.publishError("Unknown error: " + str(e))
        # Exception handling is important, lets users know what went wrong

    ## Publish error message
    # @param errorMsg Error description string
    # @details Publishes error info via TransformStamped (reusing message type)
    def publishError(self, errorMsg):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "error"
        t.child_frame_id = errorMsg  # Put error message in child_frame_id
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 0.0  # w=0 indicates this is an error message
        self.resultPub.publish(t)
        self.get_logger().error(errorMsg)
        # Why not define a separate error message type?
        # Could define one, but reusing TransformStamped simplifies things


## Main function
def main(args=None):
    rclpy.init(args=args)
    node = TfListenerNode()
    rclpy.spin(node)
    node.destroy_node()


if __name__ == "__main__":
    main()
