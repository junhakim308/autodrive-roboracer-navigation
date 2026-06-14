#!/usr/bin/env python3

import csv
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .waypoint_io import DEFAULT_RAW_WAYPOINTS, yaw_from_quaternion


class WaypointRecorder(Node):
    def __init__(self):
        super().__init__("autodrive_waypoint_recorder")
        self.declare_parameter("vehicle_id", 1)
        self.declare_parameter("output_csv", str(DEFAULT_RAW_WAYPOINTS))
        self.declare_parameter("min_distance", 0.05)
        self.declare_parameter("record_hz", 20.0)

        self.vehicle_id = int(self.get_parameter("vehicle_id").value)
        self.output_csv = Path(str(self.get_parameter("output_csv").value))
        self.min_distance = float(self.get_parameter("min_distance").value)
        self.latest_odom = None
        self.last_written_xy = None
        self.count = 0

        self.output_csv.parent.mkdir(parents=True, exist_ok=True)
        self.file = open(self.output_csv, "w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(["t_sec", "x_m", "y_m", "yaw", "speed_mps"])

        topic = f"/autodrive/roboracer_{self.vehicle_id}/odom"
        self.create_subscription(Odometry, topic, self.odom_cb, 10)
        self.timer = self.create_timer(1.0 / float(self.get_parameter("record_hz").value), self.record)
        self.get_logger().info(f"Recording {topic} to {self.output_csv}")

    def odom_cb(self, msg):
        self.latest_odom = msg

    def record(self):
        if self.latest_odom is None:
            return
        msg = self.latest_odom
        pos = msg.pose.pose.position
        xy = (float(pos.x), float(pos.y))
        if self.last_written_xy is not None:
            dx = xy[0] - self.last_written_xy[0]
            dy = xy[1] - self.last_written_xy[1]
            if (dx * dx + dy * dy) ** 0.5 < self.min_distance:
                return

        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        lin = msg.twist.twist.linear
        speed = (lin.x * lin.x + lin.y * lin.y + lin.z * lin.z) ** 0.5
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.writer.writerow([f"{stamp:.9f}", f"{xy[0]:.6f}", f"{xy[1]:.6f}", f"{yaw:.9f}", f"{speed:.6f}"])
        self.file.flush()
        self.last_written_xy = xy
        self.count += 1
        if self.count % 50 == 0:
            self.get_logger().info(f"Recorded {self.count} points")

    def close(self):
        self.file.flush()
        self.file.close()
        self.get_logger().info(f"Wrote {self.count} points to {self.output_csv}")


def main(args=None):
    rclpy.init(args=args)
    node = WaypointRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
