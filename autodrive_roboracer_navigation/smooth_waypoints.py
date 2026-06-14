#!/usr/bin/env python3

import argparse

from .waypoint_io import (
    DEFAULT_RAW_WAYPOINTS,
    DEFAULT_WAYPOINTS,
    filter_min_distance,
    read_xy_csv,
    resample_polyline,
    smooth_closed_points,
    write_waypoints,
)


def main():
    parser = argparse.ArgumentParser(description="Smooth and resample a manually driven AutoDRIVE odom trace.")
    parser.add_argument("--input", default=str(DEFAULT_RAW_WAYPOINTS), help="Raw waypoint CSV from waypoint_recorder.")
    parser.add_argument("--output", default=str(DEFAULT_WAYPOINTS), help="Output centerline waypoint CSV.")
    parser.add_argument("--spacing", type=float, default=0.25, help="Output waypoint spacing in meters.")
    parser.add_argument("--min-input-distance", type=float, default=0.10, help="Drop raw points closer than this before smoothing.")
    parser.add_argument("--smooth-passes", type=int, default=3, help="Closed moving-average smoothing passes.")
    parser.add_argument("--open", action="store_true", help="Do not close the path loop.")
    args, _ = parser.parse_known_args()

    raw = read_xy_csv(args.input)
    filtered = filter_min_distance(raw, args.min_input_distance)
    smoothed = smooth_closed_points(filtered, passes=args.smooth_passes)
    resampled = resample_polyline(smoothed, spacing=args.spacing, closed=not args.open)
    write_waypoints(args.output, resampled, closed=not args.open)
    print(f"raw={len(raw)} filtered={len(filtered)} output={len(resampled)}")
    print(f"Wrote {args.output}")


if __name__ == "__main__":
    main()
