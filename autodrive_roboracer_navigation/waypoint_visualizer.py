#!/usr/bin/env python3

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from visualization_msgs.msg import Marker

from .waypoint_io import DEFAULT_WAYPOINTS, load_waypoints


class WaypointVisualizer(Node):
    def __init__(self):
        super().__init__("autodrive_waypoint_visualizer")
        self.declare_parameter("waypoint_csv", str(DEFAULT_WAYPOINTS))
        self.declare_parameter("frame_id", "world")
        self.declare_parameter("publish_hz", 1.0)
        self.declare_parameter("marker_scale", 0.08)

        self.waypoints = load_waypoints(str(self.get_parameter("waypoint_csv").value))
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.marker_scale = float(self.get_parameter("marker_scale").value)

        self.path_pub = self.create_publisher(Path, "/autodrive/waypoints/path", 1)
        self.marker_pub = self.create_publisher(Marker, "/autodrive/waypoints/marker", 1)
        self.timer = self.create_timer(1.0 / float(self.get_parameter("publish_hz").value), self.publish)

    def publish(self):
        now = self.get_clock().now().to_msg()
        path = Path()
        path.header.stamp = now
        path.header.frame_id = self.frame_id

        marker = Marker()
        marker.header = path.header
        marker.ns = "autodrive_waypoints"
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = self.marker_scale
        marker.scale.y = self.marker_scale
        marker.color.a = 1.0
        marker.color.r = 0.1
        marker.color.g = 0.7
        marker.color.b = 1.0

        for x, y, yaw in zip(self.waypoints.x, self.waypoints.y, self.waypoints.yaw):
            point = Point(x=float(x), y=float(y), z=0.03)
            marker.points.append(point)
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position = point
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

        self.path_pub.publish(path)
        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointVisualizer()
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
