#!/usr/bin/env python3

import argparse
import csv
import json
from collections import Counter
from pathlib import Path


SUMMARY_FIELDS = (
    "planner_type",
    "valid_run",
    "invalid_reason",
    "overtakes",
    "ghost_collisions",
    "collision_recovery_resets",
    "stuck_recovery_resets",
    "wall_respawn_events",
    "near_misses",
    "time_below_near_miss_distance_sec",
    "min_ego_ghost_distance_m",
    "progress_m",
    "laps_equivalent",
    "mean_progress_speed_mps",
    "controller_active_time_sec",
    "opponent_guard_samples",
    "boundary_guard_samples",
    "active_keepout_samples",
    "active_close_coast_samples",
    "wrap_behind_escape_samples",
    "brake_guard_samples",
    "mean_planner_latency_ms",
    "max_planner_latency_ms",
)


def short_float(value):
    if value is None or value == "":
        return ""
    if isinstance(value, (int, float)):
        return f"{value:.3f}" if isinstance(value, float) else str(value)
    return str(value)


def read_rows(summary):
    csv_path = summary.get("csv_path")
    if not csv_path:
        return []
    path = Path(csv_path)
    if not path.is_file():
        return []
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def summarize(path):
    with Path(path).open() as f:
        summary = json.load(f)
    rows = read_rows(summary)
    collisions = [row for row in rows if row.get("collision") == "1"]
    modes = Counter(row.get("controller_mode", "") for row in rows)
    phases = Counter(row.get("controller_phase", "") for row in collisions)
    reasons = Counter(row.get("controller_reason", "") for row in collisions)
    return summary, modes, phases, reasons


def print_table(records):
    headers = ("file",) + SUMMARY_FIELDS
    rows = []
    for path, summary, _, _, _ in records:
        rows.append((Path(path).name,) + tuple(short_float(summary.get(field)) for field in SUMMARY_FIELDS))
    widths = [len(header) for header in headers]
    for row in rows:
        widths = [max(width, len(cell)) for width, cell in zip(widths, row)]
    fmt = "  ".join(f"{{:<{width}}}" for width in widths)
    print(fmt.format(*headers))
    print(fmt.format(*("-" * width for width in widths)))
    for row in rows:
        print(fmt.format(*row))


def main():
    parser = argparse.ArgumentParser(description="Compare overtake benchmark JSON outputs.")
    parser.add_argument("json_files", nargs="+", help="Benchmark summary JSON files")
    args = parser.parse_args()

    records = [(path, *summarize(path)) for path in args.json_files]
    print_table(records)
    print()
    for path, _, modes, phases, reasons in records:
        print(Path(path).name)
        print(f"  modes: {modes.most_common(6)}")
        print(f"  collision_phases: {phases.most_common(6)}")
        print(f"  collision_reasons: {reasons.most_common(6)}")


if __name__ == "__main__":
    main()
