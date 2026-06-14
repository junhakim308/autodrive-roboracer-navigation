#!/usr/bin/env python3

import math
from typing import Optional

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

from .waypoint_io import (
    DEFAULT_WAYPOINTS,
    Waypoints,
    clamp,
    load_waypoints,
    normalize_angle,
    yaw_from_quaternion,
)


class PurePursuitController(Node):
    def __init__(self):
        super().__init__("autodrive_pure_pursuit_controller")

        self.declare_parameter("vehicle_id", 1)
        self.declare_parameter("waypoint_csv", str(DEFAULT_WAYPOINTS))
        self.declare_parameter("lookahead_distance", 1.2)
        self.declare_parameter("wheelbase", 0.33)
        self.declare_parameter("target_throttle", 0.25)
        self.declare_parameter("min_throttle", 0.08)
        self.declare_parameter("max_throttle", 0.45)
        self.declare_parameter("max_steering_command", 1.0)
        self.declare_parameter("steering_angle_at_command_one", 0.55)
        self.declare_parameter("steering_gain", 1.0)
        self.declare_parameter("curvature_slowdown_gain", 2.0)
        self.declare_parameter("publish_hz", 20.0)
        self.declare_parameter("start_enabled", True)

        self.vehicle_id = int(self.get_parameter("vehicle_id").value)
        self.waypoint_csv = str(self.get_parameter("waypoint_csv").value)
        self.lookahead_distance = float(self.get_parameter("lookahead_distance").value)
        self.wheelbase = float(self.get_parameter("wheelbase").value)
        self.target_throttle = float(self.get_parameter("target_throttle").value)
        self.min_throttle = float(self.get_parameter("min_throttle").value)
        self.max_throttle = float(self.get_parameter("max_throttle").value)
        self.max_steering_command = float(self.get_parameter("max_steering_command").value)
        self.steering_angle_at_command_one = float(self.get_parameter("steering_angle_at_command_one").value)
        self.steering_gain = float(self.get_parameter("steering_gain").value)
        self.curvature_slowdown_gain = float(self.get_parameter("curvature_slowdown_gain").value)
        self.enabled = bool(self.get_parameter("start_enabled").value)

        self.waypoints: Waypoints = load_waypoints(self.waypoint_csv)
        closing_length = float(
            math.hypot(self.waypoints.x[0] - self.waypoints.x[-1], self.waypoints.y[0] - self.waypoints.y[-1])
        )
        self.total_length = float(self.waypoints.s[-1] + closing_length)
        self.latest_odom: Optional[Odometry] = None
        self.last_idx = 0

        prefix = f"/autodrive/roboracer_{self.vehicle_id}"
        self.odom_topic = f"{prefix}/odom"
        self.throttle_topic = f"{prefix}/throttle_command"
        self.steering_topic = f"{prefix}/steering_command"

        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)
        self.create_subscription(Bool, "/autodrive/reset_command", self.reset_cb, 10)
        self.throttle_pub = self.create_publisher(Float32, self.throttle_topic, 1)
        self.steering_pub = self.create_publisher(Float32, self.steering_topic, 1)

        publish_hz = float(self.get_parameter("publish_hz").value)
        self.timer = self.create_timer(1.0 / publish_hz, self.control_step)

        self.get_logger().info(
            f"Loaded {len(self.waypoints)} waypoints from {self.waypoint_csv}; "
            f"publishing {self.throttle_topic}, {self.steering_topic}"
        )

    def odom_cb(self, msg: Odometry):
        self.latest_odom = msg

    def reset_cb(self, msg: Bool):
        if msg.data:
            self.last_idx = 0

    def nearest_index(self, x: float, y: float) -> int:
        dx = self.waypoints.x - x
        dy = self.waypoints.y - y
        d2 = dx * dx + dy * dy
        return int(np.argmin(d2))

    def lookahead_index(self, nearest: int) -> int:
        start_s = self.waypoints.s[nearest]
        n = len(self.waypoints)
        idx = nearest
        for step in range(n):
            idx = (nearest + step) % n
            if idx >= nearest:
                ds = self.waypoints.s[idx] - start_s
            else:
                ds = self.total_length - start_s + self.waypoints.s[idx]
            if ds >= self.lookahead_distance:
                return idx
        return nearest

    def control_step(self):
        if self.latest_odom is None or not self.enabled:
            self.publish_command(0.0, 0.0)
            return

        pose = self.latest_odom.pose.pose
        x = pose.position.x
        y = pose.position.y
        yaw = yaw_from_quaternion(pose.orientation)

        nearest = self.nearest_index(x, y)
        target_idx = self.lookahead_index(nearest)
        self.last_idx = target_idx

        tx = float(self.waypoints.x[target_idx])
        ty = float(self.waypoints.y[target_idx])
        dx = tx - x
        dy = ty - y
        ld = max(math.hypot(dx, dy), 1e-3)
        alpha = normalize_angle(math.atan2(dy, dx) - yaw)

        steering_angle = math.atan2(2.0 * self.wheelbase * math.sin(alpha), ld)
        steering_cmd = self.steering_gain * steering_angle / max(self.steering_angle_at_command_one, 1e-3)
        steering_cmd = clamp(steering_cmd, -self.max_steering_command, self.max_steering_command)

        curvature = abs(float(self.waypoints.kappa[target_idx]))
        throttle = self.target_throttle / (1.0 + self.curvature_slowdown_gain * curvature)
        throttle = clamp(throttle, self.min_throttle, self.max_throttle)

        self.publish_command(throttle, steering_cmd)

    def publish_command(self, throttle: float, steering: float):
        t = Float32()
        s = Float32()
        t.data = float(throttle)
        s.data = float(steering)
        self.throttle_pub.publish(t)
        self.steering_pub.publish(s)

    def stop(self):
        self.publish_command(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
