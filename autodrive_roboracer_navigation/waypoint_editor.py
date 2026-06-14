#!/usr/bin/env python3

import argparse
from pathlib import Path

import cv2

from .waypoint_io import (
    DEFAULT_CALIBRATION,
    DEFAULT_IMAGE,
    DEFAULT_WAYPOINTS,
    load_calibration,
    pixel_to_world,
    resample_polyline,
    save_yaml,
    smooth_closed_points,
    write_waypoints,
)


def draw(image, points):
    canvas = image.copy()
    for idx, (x, y) in enumerate(points):
        color = (0, 255, 255) if idx == 0 else (0, 255, 0)
        cv2.circle(canvas, (int(x), int(y)), 4, color, -1)
        cv2.putText(canvas, str(idx + 1), (int(x) + 6, int(y) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
    if len(points) >= 2:
        int_points = [(int(x), int(y)) for x, y in points]
        for p1, p2 in zip(int_points, int_points[1:]):
            cv2.line(canvas, p1, p2, (255, 0, 0), 2)
        cv2.line(canvas, int_points[-1], int_points[0], (255, 0, 0), 1)
    return canvas


def main():
    parser = argparse.ArgumentParser(description="Click track centerline points and export AutoDRIVE waypoint CSV.")
    parser.add_argument("--image", default=str(DEFAULT_IMAGE), help="Top-down screenshot path.")
    parser.add_argument("--calibration", default=str(DEFAULT_CALIBRATION), help="Pixel-to-world calibration YAML.")
    parser.add_argument("--output", default=str(DEFAULT_WAYPOINTS), help="Output waypoint CSV.")
    parser.add_argument("--control-output", default="", help="Optional clicked control-point YAML output.")
    parser.add_argument("--spacing", type=float, default=0.25, help="Waypoint spacing in meters.")
    parser.add_argument("--smooth-passes", type=int, default=2, help="Closed moving-average smoothing passes.")
    parser.add_argument("--open", action="store_true", help="Do not close the loop.")
    args, _ = parser.parse_known_args()

    image = cv2.imread(str(args.image), cv2.IMREAD_COLOR)
    if image is None:
        raise FileNotFoundError(f"Could not read image: {args.image}")
    calibration = load_calibration(args.calibration)
    homography = calibration["homography_pixel_to_world"]
    clicked = []

    def on_mouse(event, x, y, flags, userdata):
        if event == cv2.EVENT_LBUTTONDOWN:
            clicked.append((float(x), float(y)))

    window = "AutoDRIVE waypoint editor"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(window, on_mouse)
    print("Left-click centerline points in driving order.")
    print("Keyboard in image window: s=save, u=undo, c=clear, q=quit without saving.")

    saved = False
    try:
        while True:
            cv2.imshow(window, draw(image, clicked))
            key = cv2.waitKey(30) & 0xFF
            if key == ord("u") and clicked:
                clicked.pop()
            elif key == ord("c"):
                clicked.clear()
            elif key == ord("q"):
                break
            elif key == ord("s"):
                if len(clicked) < 3:
                    print("Need at least 3 clicked points for a closed path.")
                    continue
                world_control = [pixel_to_world(homography, p) for p in clicked]
                smoothed = smooth_closed_points(world_control, passes=args.smooth_passes)
                waypoints = resample_polyline(smoothed, spacing=args.spacing, closed=not args.open)
                write_waypoints(args.output, waypoints, closed=not args.open)
                if args.control_output:
                    data = {
                        "image": str(Path(args.image)),
                        "calibration": str(Path(args.calibration)),
                        "clicked_pixels": [[float(x), float(y)] for x, y in clicked],
                        "world_control_points": [[float(x), float(y)] for x, y in world_control],
                        "spacing": args.spacing,
                        "smooth_passes": args.smooth_passes,
                        "closed": not args.open,
                    }
                    save_yaml(args.control_output, data)
                print(f"Wrote {len(waypoints)} waypoints: {args.output}")
                saved = True
                break
    finally:
        cv2.destroyWindow(window)

    if not saved:
        print("No waypoint file written.")


if __name__ == "__main__":
    main()
