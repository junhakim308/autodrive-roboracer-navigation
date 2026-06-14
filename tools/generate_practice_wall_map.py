#!/usr/bin/env python3

import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw
from scipy.optimize import minimize


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_IMAGE = ROOT / "maps" / "practice_topdown.png"
DEFAULT_CENTERLINE = ROOT / "waypoints" / "practice_centerline.csv"
DEFAULT_INNER = ROOT / "maps" / "practice_inner_wall.csv"
DEFAULT_OUTER = ROOT / "maps" / "practice_outer_wall.csv"
DEFAULT_REPORT = ROOT / "maps" / "practice_wall_map_report.json"
DEFAULT_OVERLAY = ROOT / "maps" / "practice_wall_map_overlay.png"


def load_centerline(path: Path):
    rows = []
    with path.open(newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append(
                {
                    "x": float(row["x_m"]),
                    "y": float(row["y_m"]),
                    "s": float(row["s_m"]),
                }
            )
    if len(rows) < 3:
        raise ValueError(f"{path} must contain at least three centerline points")
    return rows


def resample_closed_centerline(rows, spacing_m=0.05):
    pts = np.asarray([[r["x"], r["y"]] for r in rows], dtype=float)
    seg = np.diff(np.vstack([pts, pts[0]]), axis=0)
    lens = np.hypot(seg[:, 0], seg[:, 1])
    cumulative = np.r_[0.0, np.cumsum(lens)]
    total = cumulative[-1]
    samples = np.arange(0.0, total, spacing_m)
    out = []
    for s in samples:
        idx = int(np.searchsorted(cumulative, s, side="right") - 1)
        idx = min(idx, len(seg) - 1)
        ratio = (s - cumulative[idx]) / max(lens[idx], 1e-9)
        p = pts[idx] + ratio * seg[idx]
        out.append((float(p[0]), float(p[1]), float(s)))
    return np.asarray(out, dtype=float)


def make_wall_mask(image_rgb):
    gray = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2GRAY)
    raw = (gray < 45).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(raw, 8)
    mask = np.zeros_like(raw, dtype=np.uint8)
    for idx in range(1, count):
        area = stats[idx, cv2.CC_STAT_AREA]
        if area >= 1000:
            mask[labels == idx] = 1
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8), iterations=1)
    mask = cv2.dilate(mask, np.ones((3, 3), np.uint8), iterations=1)
    return mask


def make_wall_edge_mask(image_rgb, dark_wall_mask):
    gray = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    edges = cv2.Canny(blurred, 30, 90)
    edges = cv2.dilate(edges, np.ones((3, 3), np.uint8), iterations=1)
    dist_to_dark = cv2.distanceTransform((1 - dark_wall_mask).astype(np.uint8), cv2.DIST_L2, 3)
    return edges, dist_to_dark


class PixelTransform:
    def __init__(self, params, x_min, x_max, y_min, y_max):
        self.u_min, self.u_max, self.v_min, self.v_max = [float(x) for x in params]
        self.x_min = float(x_min)
        self.x_max = float(x_max)
        self.y_min = float(y_min)
        self.y_max = float(y_max)

    def world_to_pixel(self, points_xy):
        points = np.asarray(points_xy, dtype=float)
        x = points[:, 0]
        y = points[:, 1]
        u = self.u_min + (self.y_max - y) / (self.y_max - self.y_min) * (self.u_max - self.u_min)
        v = self.v_min + (self.x_max - x) / (self.x_max - self.x_min) * (self.v_max - self.v_min)
        return np.c_[u, v]

    def pixel_to_world(self, points_uv):
        points = np.asarray(points_uv, dtype=float)
        u = points[:, 0]
        v = points[:, 1]
        y = self.y_max - (u - self.u_min) / (self.u_max - self.u_min) * (self.y_max - self.y_min)
        x = self.x_max - (v - self.v_min) / (self.v_max - self.v_min) * (self.x_max - self.x_min)
        return np.c_[x, y]

    def approx_px_to_m(self):
        sx = abs((self.x_max - self.x_min) / (self.v_max - self.v_min))
        sy = abs((self.y_max - self.y_min) / (self.u_max - self.u_min))
        return float(0.5 * (sx + sy))

    def as_dict(self):
        return {
            "u_min": self.u_min,
            "u_max": self.u_max,
            "v_min": self.v_min,
            "v_max": self.v_max,
            "x_min": self.x_min,
            "x_max": self.x_max,
            "y_min": self.y_min,
            "y_max": self.y_max,
        }


def ray_distance(mask, point, normal, sign, max_dist_px=240):
    h, w = mask.shape
    for dist in range(4, max_dist_px):
        q = point + sign * dist * normal
        u = int(round(q[0]))
        v = int(round(q[1]))
        if u < 0 or u >= w or v < 0 or v >= h:
            return None, None
        if mask[v, u]:
            return float(dist), np.asarray([float(u), float(v)], dtype=float)
    return None, None


def ray_wall_surface(edge_mask, dist_to_dark, point, normal, sign, dark_distance, max_edge_to_dark_px=24):
    if dark_distance is None:
        return None, None
    h, w = edge_mask.shape
    start = max(5, int(dark_distance) - 50)
    stop = max(6, int(dark_distance))
    for dist in range(start, stop):
        q = point + sign * dist * normal
        u = int(round(q[0]))
        v = int(round(q[1]))
        if u < 0 or u >= w or v < 0 or v >= h:
            continue
        # Keep only edges attached to the dark wall body. This rejects the car
        # silhouette and floor texture if a ray passes through them before the wall.
        if edge_mask[v, u] and dist_to_dark[v, u] <= max_edge_to_dark_px:
            return float(dist), np.asarray([float(u), float(v)], dtype=float)
    return None, None


def centerline_normals(pixel_points):
    prev_pts = np.roll(pixel_points, 1, axis=0)
    next_pts = np.roll(pixel_points, -1, axis=0)
    tangents = next_pts - prev_pts
    lengths = np.linalg.norm(tangents, axis=1) + 1e-9
    return np.c_[-tangents[:, 1] / lengths, tangents[:, 0] / lengths]


def optimize_transform(mask, centerline_xy):
    h, w = mask.shape
    x_min, x_max = centerline_xy[:, 0].min(), centerline_xy[:, 0].max()
    y_min, y_max = centerline_xy[:, 1].min(), centerline_xy[:, 1].max()
    sample = centerline_xy[:: max(1, len(centerline_xy) // 48)]

    def make(params):
        return PixelTransform(params, x_min, x_max, y_min, y_max)

    def score(params):
        u_min, u_max, v_min, v_max = params
        if not (40 < u_min < 450 and 1000 < u_max < w - 10):
            return 1e6
        if not (70 < v_min < 330 and 360 < v_max < h - 20):
            return 1e6
        if u_max - u_min < 850 or v_max - v_min < 220:
            return 1e6
        transform = make(params)
        pixels = transform.world_to_pixel(sample)
        if np.any(pixels[:, 0] < 4) or np.any(pixels[:, 0] >= w - 4):
            return 1e6
        if np.any(pixels[:, 1] < 4) or np.any(pixels[:, 1] >= h - 4):
            return 1e6
        normals = centerline_normals(pixels)
        missing = 0
        on_wall = 0
        distances = []
        for point, normal in zip(pixels, normals):
            if mask[int(round(point[1])), int(round(point[0]))]:
                on_wall += 1
            d_pos, _ = ray_distance(mask, point, normal, 1)
            d_neg, _ = ray_distance(mask, point, normal, -1)
            if d_pos is None or d_neg is None:
                missing += 1
                continue
            distances.append((d_pos, d_neg))
        if len(distances) < 0.75 * len(sample):
            return 1e5 + 1000 * missing + 5000 * on_wall
        arr = np.asarray(distances, dtype=float)
        balance = np.mean(np.abs(arr[:, 0] - arr[:, 1]))
        too_close = np.mean(np.maximum(0.0, 22.0 - np.minimum(arr[:, 0], arr[:, 1])) ** 2)
        too_far = np.mean(np.maximum(0.0, np.maximum(arr[:, 0], arr[:, 1]) - 135.0) ** 2)
        mean_clearance = np.mean(np.minimum(arr[:, 0], arr[:, 1]))
        return 8.0 * balance + 0.15 * (too_close + too_far) - 0.7 * mean_clearance + 1000 * missing + 2000 * on_wall

    initial = np.asarray([186.5, 1397.0, 184.5, 542.0], dtype=float)
    result = minimize(
        score,
        initial,
        method="Nelder-Mead",
        options={"maxiter": 500, "xatol": 0.2, "fatol": 0.2},
    )
    transform = make(result.x)
    return transform, {"success": bool(result.success), "score": float(result.fun)}


def polygon_area(points_uv):
    pts = np.asarray(points_uv, dtype=float)
    x = pts[:, 0]
    y = pts[:, 1]
    return float(0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


def write_wall_csv(path, world_points, pixel_points, s_values, clearance_m):
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["x_m", "y_m", "pixel_u", "pixel_v", "s_ref_m", "clearance_from_centerline_m"])
        for world, pixel, s, clearance in zip(world_points, pixel_points, s_values, clearance_m):
            writer.writerow(
                [
                    f"{world[0]:.6f}",
                    f"{world[1]:.6f}",
                    f"{pixel[0]:.3f}",
                    f"{pixel[1]:.3f}",
                    f"{s:.6f}",
                    f"{clearance:.6f}",
                ]
            )


def draw_overlay(image_rgb, center_pixels, inner_pixels, outer_pixels, out_path):
    image = Image.fromarray(image_rgb).convert("RGB")
    draw = ImageDraw.Draw(image)
    draw.line([tuple(p) for p in outer_pixels] + [tuple(outer_pixels[0])], fill=(0, 160, 255), width=3)
    draw.line([tuple(p) for p in inner_pixels] + [tuple(inner_pixels[0])], fill=(255, 220, 0), width=3)
    draw.line([tuple(p) for p in center_pixels] + [tuple(center_pixels[0])], fill=(255, 0, 0), width=2)
    for p in center_pixels[:: max(1, len(center_pixels) // 24)]:
        draw.ellipse((p[0] - 3, p[1] - 3, p[0] + 3, p[1] + 3), fill=(0, 255, 0))
    image.save(out_path)


def main():
    center_rows = load_centerline(DEFAULT_CENTERLINE)
    centerline = resample_closed_centerline(center_rows)
    center_xy = centerline[:, :2]
    s_values = centerline[:, 2]

    image_rgb = np.asarray(Image.open(DEFAULT_IMAGE).convert("RGB"))
    mask = make_wall_mask(image_rgb)
    edge_mask, dist_to_dark = make_wall_edge_mask(image_rgb, mask)
    transform, optimization = optimize_transform(mask, center_xy)

    center_pixels = transform.world_to_pixel(center_xy)
    normals = centerline_normals(center_pixels)
    px_to_m = transform.approx_px_to_m()
    side_pos_pixels = []
    side_neg_pixels = []
    side_pos_clearance = []
    side_neg_clearance = []
    missing = []
    on_wall = []

    for idx, (point, normal) in enumerate(zip(center_pixels, normals)):
        v = int(round(point[1]))
        u = int(round(point[0]))
        if mask[v, u]:
            on_wall.append(int(idx))
        d_pos_dark, p_pos_dark = ray_distance(mask, point, normal, 1)
        d_neg_dark, p_neg_dark = ray_distance(mask, point, normal, -1)
        d_pos_edge, p_pos_edge = ray_wall_surface(edge_mask, dist_to_dark, point, normal, 1, d_pos_dark)
        d_neg_edge, p_neg_edge = ray_wall_surface(edge_mask, dist_to_dark, point, normal, -1, d_neg_dark)
        d_pos = d_pos_edge if d_pos_edge is not None else d_pos_dark
        p_pos = p_pos_edge if p_pos_edge is not None else p_pos_dark
        d_neg = d_neg_edge if d_neg_edge is not None else d_neg_dark
        p_neg = p_neg_edge if p_neg_edge is not None else p_neg_dark
        if d_pos is None or d_neg is None:
            missing.append(int(idx))
            continue
        side_pos_pixels.append(p_pos)
        side_neg_pixels.append(p_neg)
        side_pos_clearance.append(d_pos * px_to_m)
        side_neg_clearance.append(d_neg * px_to_m)

    if missing:
        raise RuntimeError(f"Failed to ray-cast both walls for {len(missing)} centerline samples")

    side_pos_pixels = np.asarray(side_pos_pixels, dtype=float)
    side_neg_pixels = np.asarray(side_neg_pixels, dtype=float)
    side_pos_clearance = np.asarray(side_pos_clearance, dtype=float)
    side_neg_clearance = np.asarray(side_neg_clearance, dtype=float)

    pos_area = polygon_area(side_pos_pixels)
    neg_area = polygon_area(side_neg_pixels)
    if pos_area > neg_area:
        outer_pixels, outer_clearance = side_pos_pixels, side_pos_clearance
        inner_pixels, inner_clearance = side_neg_pixels, side_neg_clearance
    else:
        outer_pixels, outer_clearance = side_neg_pixels, side_neg_clearance
        inner_pixels, inner_clearance = side_pos_pixels, side_pos_clearance

    inner_world = transform.pixel_to_world(inner_pixels)
    outer_world = transform.pixel_to_world(outer_pixels)

    write_wall_csv(DEFAULT_INNER, inner_world, inner_pixels, s_values, inner_clearance)
    write_wall_csv(DEFAULT_OUTER, outer_world, outer_pixels, s_values, outer_clearance)
    draw_overlay(image_rgb, center_pixels, inner_pixels, outer_pixels, DEFAULT_OVERLAY)

    min_clearance = float(min(inner_clearance.min(), outer_clearance.min()))
    report = {
        "source_image": str(DEFAULT_IMAGE),
        "source_centerline": str(DEFAULT_CENTERLINE),
        "inner_wall_csv": str(DEFAULT_INNER),
        "outer_wall_csv": str(DEFAULT_OUTER),
        "overlay_png": str(DEFAULT_OVERLAY),
        "method": "topdown_wall_edge_plus_centerline_normal_raycast",
        "wall_mask_threshold_gray_lt": 45,
        "wall_component_min_area_px": 1000,
        "wall_surface_edge": {
            "canny_low_threshold": 30,
            "canny_high_threshold": 90,
            "search_window_before_dark_wall_px": 50,
            "max_edge_distance_to_dark_wall_px": 24,
            "fallback": "dark_wall_first_hit",
        },
        "sample_spacing_m": 0.05,
        "pixel_to_world_transform": transform.as_dict(),
        "optimization": optimization,
        "samples": int(len(centerline)),
        "centerline_points_on_wall_mask": on_wall,
        "centerline_collides_wall_mask": bool(on_wall),
        "min_centerline_wall_clearance_m": min_clearance,
        "mean_inner_clearance_m": float(inner_clearance.mean()),
        "mean_outer_clearance_m": float(outer_clearance.mean()),
        "min_inner_clearance_m": float(inner_clearance.min()),
        "min_outer_clearance_m": float(outer_clearance.min()),
        "inner_polygon_area_px2": float(polygon_area(inner_pixels)),
        "outer_polygon_area_px2": float(polygon_area(outer_pixels)),
    }
    with DEFAULT_REPORT.open("w") as f:
        json.dump(report, f, indent=2, sort_keys=True)
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
