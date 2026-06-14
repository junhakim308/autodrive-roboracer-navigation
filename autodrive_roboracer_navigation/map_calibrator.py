#!/usr/bin/env python3

import argparse
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry

from .waypoint_io import (
    DEFAULT_CALIBRATION,
    DEFAULT_IMAGE,
    correspondence_arrays,
    parse_csv_points,
    save_yaml,
)


class OdomCapture:
    def __init__(self, topic: str):
        rclpy.init(args=None)
        self.node = rclpy.create_node("autodrive_map_calibrator")
        self.latest_xy = None
        self.node.create_subscription(Odometry, topic, self._odom_cb, 10)

    def _odom_cb(self, msg: Odometry):
        self.latest_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def spin_once(self):
        rclpy.spin_once(self.node, timeout_sec=0.02)

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()


def draw_points(image, correspondences, pending):
    canvas = image.copy()
    for idx, item in enumerate(correspondences, start=1):
        x, y = map(int, item["pixel"])
        cv2.circle(canvas, (x, y), 5, (0, 255, 0), -1)
        cv2.putText(canvas, str(idx), (x + 8, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    if pending is not None:
        x, y = map(int, pending)
        cv2.circle(canvas, (x, y), 6, (0, 0, 255), -1)
    return canvas


def compute_homography(correspondences):
    pixels, worlds = correspondence_arrays(correspondences)
    if len(pixels) < 4:
        raise ValueError("At least four calibration correspondences are required")
    homography, mask = cv2.findHomography(pixels, worlds, method=0)
    if homography is None:
        raise ValueError("Failed to compute homography")
    return homography, mask


def interactive_collect(image, odom_topic):
    capture = OdomCapture(odom_topic)
    correspondences = []
    pending = {"pixel": None}

    def on_mouse(event, x, y, flags, userdata):
        if event == cv2.EVENT_LBUTTONDOWN:
            pending["pixel"] = [float(x), float(y)]

    window = "AutoDRIVE map calibration"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(window, on_mouse)

    print("Left-click a visible reference point on the screenshot.")
    print("After each click, enter 'world_x world_y'. Press Enter with no text to use latest /odom.")
    print("Keyboard in image window: u=undo, q=finish.")

    try:
        while True:
            capture.spin_once()
            cv2.imshow(window, draw_points(image, correspondences, pending["pixel"]))
            key = cv2.waitKey(30) & 0xFF
            if key == ord("u") and correspondences:
                removed = correspondences.pop()
                print(f"Removed point {removed}")
            elif key == ord("q"):
                break

            if pending["pixel"] is not None:
                pixel = pending["pixel"]
                latest = capture.latest_xy
                suffix = f" [Enter uses latest odom {latest[0]:.3f} {latest[1]:.3f}]" if latest else ""
                text = input(f"Pixel {pixel[0]:.1f},{pixel[1]:.1f} -> world x y{suffix}: ").strip()
                if text:
                    parts = text.replace(",", " ").split()
                    if len(parts) != 2:
                        print("Expected two numbers; point ignored.")
                    else:
                        world = [float(parts[0]), float(parts[1])]
                        correspondences.append({"pixel": pixel, "world": world})
                elif latest is not None:
                    correspondences.append({"pixel": pixel, "world": [float(latest[0]), float(latest[1])]})
                else:
                    print("No latest odom yet; point ignored.")
                pending["pixel"] = None
    finally:
        capture.close()
        cv2.destroyWindow(window)

    return correspondences


def main():
    parser = argparse.ArgumentParser(description="Create pixel-to-world calibration for AutoDRIVE map screenshots.")
    parser.add_argument("--image", default=str(DEFAULT_IMAGE), help="Top-down screenshot path.")
    parser.add_argument("--output", default=str(DEFAULT_CALIBRATION), help="Output calibration YAML.")
    parser.add_argument("--odom-topic", default="/autodrive/roboracer_1/odom", help="Odometry topic for blank-enter capture.")
    parser.add_argument("--points-csv", default="", help="Optional CSV with pixel_x,pixel_y,world_x,world_y.")
    args, _ = parser.parse_known_args()

    image_path = Path(args.image)
    image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    if image is None:
        raise FileNotFoundError(f"Could not read image: {image_path}")

    if args.points_csv:
        correspondences = parse_csv_points(args.points_csv)
    else:
        correspondences = interactive_collect(image, args.odom_topic)

    homography, mask = compute_homography(correspondences)
    data = {
        "image": str(image_path),
        "odom_topic": args.odom_topic,
        "homography_pixel_to_world": homography.tolist(),
        "correspondences": correspondences,
        "inlier_mask": mask.astype(int).reshape(-1).tolist() if mask is not None else [],
    }
    save_yaml(args.output, data)
    print(yaml.safe_dump(data, sort_keys=False))
    print(f"Wrote calibration: {args.output}")


if __name__ == "__main__":
    main()
