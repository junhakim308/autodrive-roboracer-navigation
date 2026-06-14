#!/usr/bin/env python3

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class RoboRacerTfBridge(Node):
    def __init__(self):
        super().__init__("roboracer_tf_bridge")
        self.declare_parameter("odom_topic", "/autodrive/roboracer_1/odom")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "roboracer_1")
        self.declare_parameter("lidar_frame", "lidar")

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.lidar_frame = str(self.get_parameter("lidar_frame").value)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.create_subscription(Odometry, str(self.get_parameter("odom_topic").value), self.odom_cb, 10)
        self.publish_static_sensor_frames()
        self.get_logger().info(
            f"Publishing RViz TF from {self.map_frame}->{self.base_frame}->{self.lidar_frame}"
        )

    def publish_static_sensor_frames(self):
        now = self.get_clock().now().to_msg()
        map_anchor = TransformStamped()
        map_anchor.header.stamp = now
        map_anchor.header.frame_id = self.map_frame
        map_anchor.child_frame_id = "map_anchor"
        map_anchor.transform.rotation.w = 1.0

        lidar = TransformStamped()
        lidar.header.stamp = now
        lidar.header.frame_id = self.base_frame
        lidar.child_frame_id = self.lidar_frame
        lidar.transform.translation.x = 0.2733
        lidar.transform.translation.y = 0.0
        lidar.transform.translation.z = 0.096
        lidar.transform.rotation.w = 1.0
        self.static_broadcaster.sendTransform([map_anchor, lidar])

    def odom_cb(self, msg: Odometry):
        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = self.map_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z
        transform.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = RoboRacerTfBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
