#!/usr/bin/env python3

import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker

from .overtake_common import ProgressEstimator, TrackModel, yaw_to_quaternion
from .waypoint_io import DEFAULT_WAYPOINTS, load_waypoints, yaw_from_quaternion


class GhostOpponentNode(Node):
    def __init__(self):
        super().__init__("ghost_opponent_node")
        self.declare_parameter("waypoint_csv", str(DEFAULT_WAYPOINTS))
        self.declare_parameter("ego_odom_topic", "/autodrive/roboracer_1/odom")
        self.declare_parameter("ghost_odom_topic", "/opponent/odom")
        self.declare_parameter("ghost_marker_topic", "/opponent/marker")
        self.declare_parameter("ghost_speed", 0.75)
        self.declare_parameter("ghost_progress_offset_ratio", 0.5)
        self.declare_parameter("ghost_progress_offset_m", -1.0)
        self.declare_parameter("ghost_start_s", -1.0)
        self.declare_parameter("publish_hz", 20.0)
        self.declare_parameter("frame_id", "map")

        self.track = TrackModel(load_waypoints(str(self.get_parameter("waypoint_csv").value)))
        self.estimator = ProgressEstimator(self.track)
        self.ghost_speed = float(self.get_parameter("ghost_speed").value)
        self.offset_ratio = float(self.get_parameter("ghost_progress_offset_ratio").value)
        self.offset_m = float(self.get_parameter("ghost_progress_offset_m").value)
        self.start_s = float(self.get_parameter("ghost_start_s").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.ghost_s = self.initial_ghost_s()
        self.last_update = time.time()
        self.latest_ego: Optional[Odometry] = None
        self.pending_reset_from_ego = False

        self.odom_pub = self.create_publisher(Odometry, str(self.get_parameter("ghost_odom_topic").value), 10)
        self.marker_pub = self.create_publisher(Marker, str(self.get_parameter("ghost_marker_topic").value), 1)
        self.create_subscription(Odometry, str(self.get_parameter("ego_odom_topic").value), self.ego_cb, 10)
        self.create_subscription(Bool, "/autodrive/reset_command", self.reset_cb, 10)

        publish_hz = float(self.get_parameter("publish_hz").value)
        self.timer = self.create_timer(1.0 / publish_hz, self.publish_step)
        placement = f"start_s={self.start_s:.2f}" if self.start_s >= 0.0 else (
            f"offset_m={self.offset_m:.2f}" if self.offset_m >= 0.0 else f"offset_ratio={self.offset_ratio:.2f}"
        )
        self.get_logger().info(
            f"Ghost opponent publishing /opponent/odom with {placement} "
            f"on {self.track.total_length:.2f} m track"
        )

    def initial_ghost_s(self, ego_progress: Optional[float] = None) -> float:
        if self.start_s >= 0.0:
            return self.track.wrap_s(self.start_s)
        if ego_progress is not None:
            offset = self.offset_m if self.offset_m >= 0.0 else self.offset_ratio * self.track.total_length
            return self.track.wrap_s(ego_progress + offset)
        if self.offset_m >= 0.0:
            return self.track.wrap_s(self.offset_m)
        return self.track.wrap_s(self.offset_ratio * self.track.total_length)

    def ego_cb(self, msg: Odometry):
        self.latest_ego = msg
        if self.pending_reset_from_ego:
            self.reset_from_odom(msg)
            self.pending_reset_from_ego = False

    def reset_cb(self, msg: Bool):
        if msg.data:
            self.pending_reset_from_ego = True

    def reset_from_odom(self, msg: Odometry):
        pose = msg.pose.pose
        yaw = yaw_from_quaternion(pose.orientation)
        ego = self.estimator.update(pose.position.x, pose.position.y, yaw, time.time(), 0.0)
        self.ghost_s = self.initial_ghost_s(ego.progress)
        self.last_update = time.time()

    def publish_step(self):
        now = time.time()
        dt = max(now - self.last_update, 0.0)
        self.last_update = now
        self.ghost_s = self.track.wrap_s(self.ghost_s + self.ghost_speed * dt)
        pose = self.track.sample(self.ghost_s)
        self.publish_odom(pose, now)
        self.publish_marker(pose, now)

    def publish_odom(self, pose, stamp: float):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.child_frame_id = "ghost_opponent"
        msg.pose.pose.position.x = pose.x
        msg.pose.pose.position.y = pose.y
        msg.pose.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(pose.yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x = self.ghost_speed
        self.odom_pub.publish(msg)

    def publish_marker(self, pose, stamp: float):
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = self.frame_id
        marker.ns = "ghost_opponent"
        marker.id = 1
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose.position.x = pose.x
        marker.pose.position.y = pose.y
        marker.pose.position.z = 0.08
        qx, qy, qz, qw = yaw_to_quaternion(pose.yaw)
        marker.pose.orientation.x = qx
        marker.pose.orientation.y = qy
        marker.pose.orientation.z = qz
        marker.pose.orientation.w = qw
        marker.scale.x = 0.58
        marker.scale.y = 0.32
        marker.scale.z = 0.16
        marker.color.a = 0.8
        marker.color.r = 1.0
        marker.color.g = 0.25
        marker.color.b = 0.05
        marker.points.append(Point(x=pose.x, y=pose.y, z=0.0))
        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = GhostOpponentNode()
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
