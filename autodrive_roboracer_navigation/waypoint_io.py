import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Sequence, Tuple

import numpy as np
import yaml


DEFAULT_PACKAGE_DIR = Path(__file__).resolve().parents[1]
DEFAULT_IMAGE = DEFAULT_PACKAGE_DIR / "maps" / "practice_topdown.png"
DEFAULT_CALIBRATION = DEFAULT_PACKAGE_DIR / "maps" / "practice_calibration.yaml"
DEFAULT_WAYPOINTS = DEFAULT_PACKAGE_DIR / "waypoints" / "practice_centerline.csv"
DEFAULT_RAW_WAYPOINTS = DEFAULT_PACKAGE_DIR / "waypoints" / "practice_manual_raw.csv"


@dataclass
class Waypoints:
    x: np.ndarray
    y: np.ndarray
    yaw: np.ndarray
    kappa: np.ndarray
    s: np.ndarray

    def __len__(self):
        return int(self.x.shape[0])


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def load_waypoints(path: str) -> Waypoints:
    xs, ys, yaws, kappas, ss = [], [], [], [], []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        required = {"x_m", "y_m", "yaw", "kappa", "s_m"}
        missing = required.difference(reader.fieldnames or [])
        if missing:
            raise ValueError(f"{path} missing columns: {sorted(missing)}")
        for row in reader:
            xs.append(float(row["x_m"]))
            ys.append(float(row["y_m"]))
            yaws.append(float(row["yaw"]))
            kappas.append(float(row["kappa"]))
            ss.append(float(row["s_m"]))
    if len(xs) < 2:
        raise ValueError(f"{path} must contain at least two waypoints")
    return Waypoints(
        x=np.asarray(xs, dtype=float),
        y=np.asarray(ys, dtype=float),
        yaw=np.asarray(yaws, dtype=float),
        kappa=np.asarray(kappas, dtype=float),
        s=np.asarray(ss, dtype=float),
    )


def write_waypoints(path: str, points: Sequence[Tuple[float, float]], closed: bool = True):
    path_obj = Path(path)
    path_obj.parent.mkdir(parents=True, exist_ok=True)
    x, y = np.asarray(points, dtype=float).T
    yaw, kappa, s = estimate_geometry(x, y, closed=closed)
    with open(path_obj, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["x_m", "y_m", "yaw", "kappa", "s_m"])
        for row in zip(x, y, yaw, kappa, s):
            writer.writerow([f"{row[0]:.6f}", f"{row[1]:.6f}", f"{row[2]:.9f}", f"{row[3]:.9f}", f"{row[4]:.6f}"])


def read_xy_csv(path: str) -> List[Tuple[float, float]]:
    points = []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        fields = reader.fieldnames or []
        if {"x_m", "y_m"}.issubset(fields):
            x_key, y_key = "x_m", "y_m"
        elif {"x", "y"}.issubset(fields):
            x_key, y_key = "x", "y"
        else:
            raise ValueError(f"{path} must contain x_m,y_m or x,y columns")
        for row in reader:
            points.append((float(row[x_key]), float(row[y_key])))
    if len(points) < 2:
        raise ValueError(f"{path} must contain at least two points")
    return points


def filter_min_distance(points: Sequence[Tuple[float, float]], min_distance: float) -> List[Tuple[float, float]]:
    if not points:
        return []
    filtered = [points[0]]
    for point in points[1:]:
        if math.hypot(point[0] - filtered[-1][0], point[1] - filtered[-1][1]) >= min_distance:
            filtered.append(point)
    return filtered


def estimate_geometry(x: np.ndarray, y: np.ndarray, closed: bool = True):
    n = len(x)
    if n < 2:
        raise ValueError("At least two points are required")

    if closed and n >= 3:
        x_prev, x_next = np.roll(x, 1), np.roll(x, -1)
        y_prev, y_next = np.roll(y, 1), np.roll(y, -1)
    else:
        x_prev = np.r_[x[0], x[:-1]]
        x_next = np.r_[x[1:], x[-1]]
        y_prev = np.r_[y[0], y[:-1]]
        y_next = np.r_[y[1:], y[-1]]

    dx = x_next - x_prev
    dy = y_next - y_prev
    yaw = np.arctan2(dy, dx)

    ds = np.hypot(np.diff(x), np.diff(y))
    s = np.r_[0.0, np.cumsum(ds)]
    if closed and n > 2:
        total = s[-1] + float(np.hypot(x[0] - x[-1], y[0] - y[-1]))
    else:
        total = max(s[-1], 1e-6)

    yaw_unwrapped = np.unwrap(yaw)
    if n >= 3:
        ds_center = np.maximum(np.hypot(dx, dy) / 2.0, 1e-6)
        kappa = np.gradient(yaw_unwrapped) / ds_center
    else:
        kappa = np.zeros(n, dtype=float)

    if closed and total > 0:
        s = np.minimum(s, total)
    return yaw, kappa, s


def resample_polyline(points: Sequence[Tuple[float, float]], spacing: float, closed: bool = True):
    pts = np.asarray(points, dtype=float)
    if len(pts) < 2:
        raise ValueError("At least two clicked points are required")
    if closed:
        pts_ext = np.vstack([pts, pts[0]])
    else:
        pts_ext = pts

    segments = np.diff(pts_ext, axis=0)
    lengths = np.hypot(segments[:, 0], segments[:, 1])
    cumulative = np.r_[0.0, np.cumsum(lengths)]
    total = cumulative[-1]
    if total <= 1e-6:
        raise ValueError("Clicked points have zero path length")

    samples = np.arange(0.0, total, spacing)
    if not closed and samples[-1] < total:
        samples = np.r_[samples, total]

    result = []
    for dist in samples:
        idx = int(np.searchsorted(cumulative, dist, side="right") - 1)
        idx = min(idx, len(segments) - 1)
        seg_len = max(lengths[idx], 1e-9)
        ratio = (dist - cumulative[idx]) / seg_len
        p = pts_ext[idx] + ratio * segments[idx]
        result.append((float(p[0]), float(p[1])))
    return result


def smooth_closed_points(points: Sequence[Tuple[float, float]], passes: int = 2):
    pts = np.asarray(points, dtype=float)
    if passes <= 0 or len(pts) < 4:
        return [(float(x), float(y)) for x, y in pts]
    for _ in range(passes):
        pts = 0.25 * np.roll(pts, 1, axis=0) + 0.5 * pts + 0.25 * np.roll(pts, -1, axis=0)
    return [(float(x), float(y)) for x, y in pts]


def pixel_to_world(homography: Sequence[Sequence[float]], pixel: Tuple[float, float]):
    h = np.asarray(homography, dtype=float)
    vec = np.asarray([pixel[0], pixel[1], 1.0], dtype=float)
    out = h @ vec
    if abs(out[2]) < 1e-9:
        raise ValueError("Invalid homography projection")
    return float(out[0] / out[2]), float(out[1] / out[2])


def load_calibration(path: str):
    with open(path) as f:
        data = yaml.safe_load(f)
    if "homography_pixel_to_world" not in data:
        raise ValueError(f"{path} missing homography_pixel_to_world")
    return data


def save_yaml(path: str, data):
    path_obj = Path(path)
    path_obj.parent.mkdir(parents=True, exist_ok=True)
    with open(path_obj, "w") as f:
        yaml.safe_dump(data, f, sort_keys=False)


def parse_csv_points(path: str):
    pairs = []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        required = {"pixel_x", "pixel_y", "world_x", "world_y"}
        missing = required.difference(reader.fieldnames or [])
        if missing:
            raise ValueError(f"{path} missing columns: {sorted(missing)}")
        for row in reader:
            pairs.append(
                {
                    "pixel": [float(row["pixel_x"]), float(row["pixel_y"])],
                    "world": [float(row["world_x"]), float(row["world_y"])],
                }
            )
    return pairs


def correspondence_arrays(correspondences: Iterable[dict]):
    pixels = []
    worlds = []
    for item in correspondences:
        pixels.append(item["pixel"])
        worlds.append(item["world"])
    return np.asarray(pixels, dtype=np.float32), np.asarray(worlds, dtype=np.float32)
