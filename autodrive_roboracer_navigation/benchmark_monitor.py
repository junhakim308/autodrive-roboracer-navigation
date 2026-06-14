#!/usr/bin/env python3

import csv
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Optional

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

from .overtake_common import ProgressEstimator, TrackModel, distance_xy
from .waypoint_io import DEFAULT_WAYPOINTS, load_waypoints, yaw_from_quaternion


class BenchmarkMonitor(Node):
    def __init__(self):
        super().__init__("benchmark_monitor")
        self.declare_parameter("planner_type", "mppi")
        self.declare_parameter("duration_sec", 600.0)
        self.declare_parameter("waypoint_csv", str(DEFAULT_WAYPOINTS))
        self.declare_parameter("ego_odom_topic", "/autodrive/roboracer_1/odom")
        self.declare_parameter("opponent_odom_topic", "/opponent/odom")
        self.declare_parameter("collision_distance", 0.14)
        self.declare_parameter("near_miss_distance", 0.30)
        self.declare_parameter("overtake_hold_sec", 1.0)
        self.declare_parameter("results_dir", "results")
        self.declare_parameter("wall_jump_distance", 1.4)
        self.declare_parameter("wall_progress_jump", 3.0)
        self.declare_parameter("throttle_topic", "/autodrive/roboracer_1/throttle_command")
        self.declare_parameter("steering_topic", "/autodrive/roboracer_1/steering_command")
        self.declare_parameter("status_topic", "/overtake/status")
        self.declare_parameter("collision_recovery_reset_enabled", False)
        self.declare_parameter("collision_recovery_cooldown_sec", 3.0)
        self.declare_parameter("collision_recovery_stop_sec", 0.35)
        self.declare_parameter("collision_recovery_wall_ignore_sec", 2.0)
        self.declare_parameter("stuck_recovery_reset_enabled", True)
        self.declare_parameter("stuck_recovery_start_grace_sec", 8.0)
        self.declare_parameter("stuck_recovery_after_sec", 5.0)
        self.declare_parameter("stuck_recovery_cooldown_sec", 8.0)
        self.declare_parameter("stuck_recovery_speed_threshold", 0.03)
        self.declare_parameter("stuck_recovery_progress_epsilon", 0.02)
        self.declare_parameter("stuck_recovery_min_throttle", 0.04)
        self.declare_parameter("boundary_trap_recovery_enabled", True)
        self.declare_parameter("boundary_trap_recovery_after_sec", 3.0)
        self.declare_parameter("boundary_trap_recovery_cooldown_sec", 8.0)
        self.declare_parameter("boundary_trap_speed_threshold", 0.03)
        self.declare_parameter("boundary_trap_progress_epsilon", 0.02)
        self.declare_parameter("initial_reset_enabled", True)
        self.declare_parameter("initial_reset_pulse_sec", 0.2)
        self.declare_parameter("initial_reset_repeats", 1)
        self.declare_parameter("initial_reset_between_sec", 0.2)
        self.declare_parameter("startup_warmup_enabled", True)
        self.declare_parameter("startup_ready_speed_threshold", 0.10)
        self.declare_parameter("startup_ready_progress_m", 0.20)
        self.declare_parameter("startup_unstick_after_sec", 4.0)
        self.declare_parameter("startup_unstick_cooldown_sec", 4.0)
        self.declare_parameter("startup_warmup_timeout_sec", 30.0)
        self.declare_parameter("min_valid_progress_m", 1.0)
        self.declare_parameter("min_overtake_ego_progress_m", 0.5)

        self.planner_type = str(self.get_parameter("planner_type").value).lower()
        self.duration_sec = float(self.get_parameter("duration_sec").value)
        self.collision_distance = float(self.get_parameter("collision_distance").value)
        self.near_miss_distance = float(self.get_parameter("near_miss_distance").value)
        self.overtake_hold_sec = float(self.get_parameter("overtake_hold_sec").value)
        self.wall_jump_distance = float(self.get_parameter("wall_jump_distance").value)
        self.wall_progress_jump = float(self.get_parameter("wall_progress_jump").value)
        self.collision_recovery_reset_enabled = bool(self.get_parameter("collision_recovery_reset_enabled").value)
        self.collision_recovery_cooldown_sec = float(self.get_parameter("collision_recovery_cooldown_sec").value)
        self.collision_recovery_stop_sec = float(self.get_parameter("collision_recovery_stop_sec").value)
        self.collision_recovery_wall_ignore_sec = float(self.get_parameter("collision_recovery_wall_ignore_sec").value)
        self.stuck_recovery_reset_enabled = bool(self.get_parameter("stuck_recovery_reset_enabled").value)
        self.stuck_recovery_start_grace_sec = float(self.get_parameter("stuck_recovery_start_grace_sec").value)
        self.stuck_recovery_after_sec = float(self.get_parameter("stuck_recovery_after_sec").value)
        self.stuck_recovery_cooldown_sec = float(self.get_parameter("stuck_recovery_cooldown_sec").value)
        self.stuck_recovery_speed_threshold = float(self.get_parameter("stuck_recovery_speed_threshold").value)
        self.stuck_recovery_progress_epsilon = float(self.get_parameter("stuck_recovery_progress_epsilon").value)
        self.stuck_recovery_min_throttle = float(self.get_parameter("stuck_recovery_min_throttle").value)
        self.boundary_trap_recovery_enabled = bool(self.get_parameter("boundary_trap_recovery_enabled").value)
        self.boundary_trap_recovery_after_sec = float(self.get_parameter("boundary_trap_recovery_after_sec").value)
        self.boundary_trap_recovery_cooldown_sec = float(self.get_parameter("boundary_trap_recovery_cooldown_sec").value)
        self.boundary_trap_speed_threshold = float(self.get_parameter("boundary_trap_speed_threshold").value)
        self.boundary_trap_progress_epsilon = float(self.get_parameter("boundary_trap_progress_epsilon").value)
        self.initial_reset_enabled = bool(self.get_parameter("initial_reset_enabled").value)
        self.initial_reset_pulse_sec = float(self.get_parameter("initial_reset_pulse_sec").value)
        self.initial_reset_repeats = int(self.get_parameter("initial_reset_repeats").value)
        self.initial_reset_between_sec = float(self.get_parameter("initial_reset_between_sec").value)
        self.startup_warmup_enabled = bool(self.get_parameter("startup_warmup_enabled").value)
        self.startup_ready_speed_threshold = float(self.get_parameter("startup_ready_speed_threshold").value)
        self.startup_ready_progress_m = float(self.get_parameter("startup_ready_progress_m").value)
        self.startup_unstick_after_sec = float(self.get_parameter("startup_unstick_after_sec").value)
        self.startup_unstick_cooldown_sec = float(self.get_parameter("startup_unstick_cooldown_sec").value)
        self.startup_warmup_timeout_sec = float(self.get_parameter("startup_warmup_timeout_sec").value)
        self.min_valid_progress_m = float(self.get_parameter("min_valid_progress_m").value)
        self.min_overtake_ego_progress_m = float(self.get_parameter("min_overtake_ego_progress_m").value)
        self.track = TrackModel(load_waypoints(str(self.get_parameter("waypoint_csv").value)))
        self.ego_estimator = ProgressEstimator(self.track)
        self.opp_estimator = ProgressEstimator(self.track)
        self.start_wall = time.time()
        self.latest_ego = None
        self.latest_opponent = None
        self.last_ego_xy = None
        self.last_ego_s = None
        self.last_throttle = 0.0
        self.last_steering = 0.0
        self.last_latency_ms = 0.0
        self.last_status = {}
        self.previous_distance = None

        self.samples = []
        self.overtakes = 0
        self.collision_events = 0
        self.near_miss_events = 0
        self.wall_events = 0
        self.collision_recovery_resets = 0
        self.stuck_recovery_resets = 0
        self.boundary_trap_recovery_resets = 0
        self.in_collision = False
        self.in_near_miss = False
        self.pass_candidate = False
        self.pass_clear_since: Optional[float] = None
        self.pass_progress_start: Optional[float] = None
        self.pass_had_collision = False
        self.min_distance = float("inf")
        self.distance_sum = 0.0
        self.distance_count = 0
        self.low_margin_time = 0.0
        self.last_sample_time = None
        self.command_smoothness = 0.0
        self.last_command = None
        self.active_time = 0.0
        self.active_samples = 0
        self.opponent_guard_samples = 0
        self.boundary_guard_samples = 0
        self.active_keepout_samples = 0
        self.pass_close_hold_samples = 0
        self.active_close_coast_samples = 0
        self.return_overlap_crawl_samples = 0
        self.mppi_return_nominal_hold_samples = 0
        self.mppi_return_crawl_suppress_samples = 0
        self.wrap_behind_escape_samples = 0
        self.brake_guard_samples = 0
        self.phase_counts = {}
        self.mode_counts = {}
        self.progress_start = None
        self.progress_last = None
        self.last_progress_delta = 0.0
        self.progress_accum = 0.0
        self.finished = False
        self.startup_ready = not self.startup_warmup_enabled
        self.startup_failed = False
        self.startup_wall_start = None
        self.startup_last_progress = None
        self.startup_progress_accum = 0.0
        self.startup_last_motion_time = None
        self.startup_last_unstick_time = -float("inf")

        timestamp = time.strftime("%Y%m%d_%H%M%S")
        root = Path(str(self.get_parameter("results_dir").value)).expanduser()
        if not root.is_absolute():
            root = Path.cwd() / root
        self.output_dir = root / self.planner_type
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.json_path = self.output_dir / f"{timestamp}.json"
        self.csv_path = self.output_dir / f"{timestamp}.csv"

        self.create_subscription(Odometry, str(self.get_parameter("ego_odom_topic").value), self.ego_cb, 10)
        self.create_subscription(Odometry, str(self.get_parameter("opponent_odom_topic").value), self.opponent_cb, 10)
        self.throttle_topic = str(self.get_parameter("throttle_topic").value)
        self.steering_topic = str(self.get_parameter("steering_topic").value)
        self.create_subscription(Float32, self.throttle_topic, self.throttle_cb, 10)
        self.create_subscription(Float32, self.steering_topic, self.steering_cb, 10)
        self.create_subscription(Float32, "/overtake/planner_latency_ms", self.latency_cb, 10)
        self.create_subscription(String, str(self.get_parameter("status_topic").value), self.status_cb, 10)
        self.throttle_pub = self.create_publisher(Float32, self.throttle_topic, 10)
        self.steering_pub = self.create_publisher(Float32, self.steering_topic, 10)
        self.reset_pub = self.create_publisher(Bool, "/autodrive/reset_command", 10)
        self.last_recovery_reset_time = -float("inf")
        self.last_stuck_recovery_time = -float("inf")
        self.last_boundary_trap_recovery_time = -float("inf")
        self.stuck_since: Optional[float] = None
        self.boundary_trap_since: Optional[float] = None
        self.ignore_wall_detection_until = -float("inf")
        if self.initial_reset_enabled:
            self.publish_initial_reset()
            self.start_wall = time.time()
        self.timer = self.create_timer(0.05, self.sample_step)
        self.get_logger().info(f"Benchmark monitor writing {self.json_path}")

    def ego_cb(self, msg: Odometry):
        pose = msg.pose.pose
        yaw = yaw_from_quaternion(pose.orientation)
        speed = msg.twist.twist.linear.x
        self.latest_ego = self.ego_estimator.update(pose.position.x, pose.position.y, yaw, time.time(), speed)

    def opponent_cb(self, msg: Odometry):
        pose = msg.pose.pose
        yaw = yaw_from_quaternion(pose.orientation)
        speed = msg.twist.twist.linear.x
        self.latest_opponent = self.opp_estimator.update(pose.position.x, pose.position.y, yaw, time.time(), speed)

    def throttle_cb(self, msg: Float32):
        self.last_throttle = float(msg.data)

    def steering_cb(self, msg: Float32):
        self.last_steering = float(msg.data)

    def latency_cb(self, msg: Float32):
        self.last_latency_ms = float(msg.data)

    def status_cb(self, msg: String):
        parsed = {}
        for token in msg.data.split():
            if "=" not in token:
                continue
            key, value = token.split("=", 1)
            parsed[key] = value
        self.last_status = parsed

    def sample_step(self):
        now = time.time()
        elapsed = now - self.start_wall
        if elapsed >= self.duration_sec:
            self.finish()
            return
        if self.latest_ego is None or self.latest_opponent is None:
            return
        if not self.startup_ready:
            self.update_startup_warmup(now)
            return

        ego = self.latest_ego
        opp = self.latest_opponent
        dist = distance_xy((ego.x, ego.y), (opp.x, opp.y))
        self.min_distance = min(self.min_distance, dist)
        self.distance_sum += dist
        self.distance_count += 1
        if self.last_sample_time is not None:
            dt = max(now - self.last_sample_time, 0.0)
            if dist < self.near_miss_distance:
                self.low_margin_time += dt
            if int(self.last_status.get("active", "0")):
                self.active_time += dt
        self.last_sample_time = now

        collision_now = dist <= self.collision_distance
        if collision_now and not self.in_collision:
            self.collision_events += 1
            self.pass_had_collision = True
            self.maybe_publish_collision_recovery(now)
        self.in_collision = collision_now

        near_now = dist <= self.near_miss_distance and not collision_now
        if near_now and not self.in_near_miss:
            self.near_miss_events += 1
        self.in_near_miss = near_now

        self.update_progress(ego)
        self.update_wall_detection(ego)
        self.update_overtake_detection(now, ego, opp, collision_now)
        status = self.last_status
        self.update_stuck_recovery(now, ego, collision_now)
        self.update_boundary_trap_recovery(now, ego, status, collision_now)
        self.update_smoothness()

        forward_gap = self.track.forward_delta(ego.progress, opp.progress)
        active = int(status.get("active", "0"))
        phase = status.get("phase", "")
        mode = status.get("planner", "")
        reason = status.get("reason", "")
        boundary_reject = status.get("boundary_reject", "")
        lateral_setup = status.get("lateral_setup", "")
        active_keepout = status.get("active_keepout", "")
        pass_close_hold = status.get("pass_close_hold", "")
        active_close_coast = status.get("active_close_coast", "")
        return_overlap_crawl = status.get("return_overlap_crawl", "")
        mppi_return_nominal_hold = status.get("mppi_return_nominal_hold", "")
        mppi_return_crawl_suppress = status.get("mppi_return_crawl_suppress", "")
        wrap_behind_escape = status.get("wrap_behind_escape", "")
        opponent_guard = status.get("opponent_guard", "")
        brake_guard = status.get("brake_guard", "")
        if active:
            self.active_samples += 1
        if opponent_guard:
            self.opponent_guard_samples += 1
        if boundary_reject:
            self.boundary_guard_samples += 1
        if active_keepout:
            self.active_keepout_samples += 1
        if pass_close_hold:
            self.pass_close_hold_samples += 1
        if active_close_coast:
            self.active_close_coast_samples += 1
        if return_overlap_crawl:
            self.return_overlap_crawl_samples += 1
        if mppi_return_nominal_hold:
            self.mppi_return_nominal_hold_samples += 1
        if mppi_return_crawl_suppress:
            self.mppi_return_crawl_suppress_samples += 1
        if wrap_behind_escape:
            self.wrap_behind_escape_samples += 1
        if brake_guard:
            self.brake_guard_samples += 1
        if phase:
            self.phase_counts[phase] = self.phase_counts.get(phase, 0) + 1
        if mode:
            self.mode_counts[mode] = self.mode_counts.get(mode, 0) + 1
        self.samples.append(
            {
                "time_sec": elapsed,
                "ego_x": ego.x,
                "ego_y": ego.y,
                "ego_s": ego.progress,
                "ego_speed": ego.speed,
                "opponent_x": opp.x,
                "opponent_y": opp.y,
                "opponent_s": opp.progress,
                "distance": dist,
                "forward_gap": forward_gap,
                "throttle": self.last_throttle,
                "steering": self.last_steering,
                "latency_ms": self.last_latency_ms,
                "collision": int(collision_now),
                "near_miss": int(near_now),
                "controller_mode": mode,
                "controller_phase": phase,
                "controller_active": active,
                "controller_reason": reason,
                "target_offset": float(status.get("target_offset", 0.0) or 0.0),
                "wall_margin": self._float_or_blank(status.get("wall_margin")),
                "left_margin": self._float_or_blank(status.get("left_margin")),
                "right_margin": self._float_or_blank(status.get("right_margin")),
                "boundary_reject": boundary_reject,
                "lateral_setup": lateral_setup,
                "active_keepout": active_keepout,
                "pass_close_hold": pass_close_hold,
                "active_close_coast": active_close_coast,
                "return_overlap_crawl": return_overlap_crawl,
                "mppi_return_nominal_hold": mppi_return_nominal_hold,
                "mppi_return_crawl_suppress": mppi_return_crawl_suppress,
                "wrap_behind_escape": wrap_behind_escape,
                "brake_guard": brake_guard,
                "opponent_distance_status": self._float_or_blank(status.get("opponent_distance")),
                "opponent_lateral_sep": self._float_or_blank(status.get("opponent_lateral_sep")),
                "opponent_guard": opponent_guard,
                "collision_recovery_resets": self.collision_recovery_resets,
                "stuck_recovery_resets": self.stuck_recovery_resets,
                "boundary_trap_recovery_resets": self.boundary_trap_recovery_resets,
            }
        )

    @staticmethod
    def _float_or_blank(value):
        if value is None:
            return ""
        try:
            return float(value)
        except (TypeError, ValueError):
            return ""

    def update_startup_warmup(self, now: float):
        ego = self.latest_ego
        if self.startup_wall_start is None:
            self.startup_wall_start = now
            self.startup_last_motion_time = now
            self.startup_last_progress = ego.progress
        if self.startup_last_progress is not None:
            ds = self.track.signed_progress_jump(self.startup_last_progress, ego.progress)
            if abs(ds) < 0.5 * self.track.total_length:
                self.startup_progress_accum += max(ds, 0.0)
        self.startup_last_progress = ego.progress

        moved = (
            abs(ego.speed) >= self.startup_ready_speed_threshold
            or self.startup_progress_accum >= self.startup_ready_progress_m
        )
        if moved:
            self.startup_ready = True
            self.start_wall = now
            self.progress_start = ego.progress
            self.progress_last = ego.progress
            self.last_progress_delta = 0.0
            self.last_sample_time = None
            self.last_ego_xy = None
            self.last_ego_s = None
            self.ignore_wall_detection_until = now + max(0.0, self.collision_recovery_wall_ignore_sec)
            return

        warmup_elapsed = now - self.startup_wall_start
        if warmup_elapsed >= self.startup_warmup_timeout_sec:
            self.startup_failed = True
            self.finish()
            return

        commanded_to_move = self.last_throttle >= self.stuck_recovery_min_throttle
        no_progress = self.startup_progress_accum < self.startup_ready_progress_m
        no_speed = abs(ego.speed) <= self.stuck_recovery_speed_threshold
        if commanded_to_move and no_progress and no_speed:
            if now - self.startup_last_motion_time >= self.startup_unstick_after_sec:
                if now - self.startup_last_unstick_time >= self.startup_unstick_cooldown_sec:
                    self.publish_recovery_reset(now)
                    self.startup_last_unstick_time = now
                    self.startup_last_motion_time = now
                    self.startup_progress_accum = 0.0
                    self.startup_last_progress = None
        else:
            self.startup_last_motion_time = now

    def update_wall_detection(self, ego):
        xy = (ego.x, ego.y)
        if time.time() < self.ignore_wall_detection_until:
            self.last_ego_xy = xy
            self.last_ego_s = ego.progress
            return
        if self.last_ego_xy is not None and self.last_ego_s is not None:
            xy_jump = math.hypot(xy[0] - self.last_ego_xy[0], xy[1] - self.last_ego_xy[1])
            progress_jump = abs(self.track.signed_progress_jump(self.last_ego_s, ego.progress))
            if xy_jump > self.wall_jump_distance and progress_jump > self.wall_progress_jump:
                self.wall_events += 1
                self.pass_candidate = False
                self.pass_clear_since = None
                self.pass_progress_start = None
        self.last_ego_xy = xy
        self.last_ego_s = ego.progress

    def update_overtake_detection(self, now: float, ego, opp, collision_now: bool):
        ego_behind_gap = self.track.forward_delta(ego.progress, opp.progress)
        ego_ahead_gap = self.track.forward_delta(opp.progress, ego.progress)
        approaching_to_pass = 0.25 < ego_behind_gap < 4.5
        clear_after_pass = 0.4 < ego_ahead_gap < 5.5
        near_pass_region = approaching_to_pass or 0.0 < ego_ahead_gap < 5.5
        if (approaching_to_pass or clear_after_pass) and not self.pass_candidate:
            self.pass_candidate = True
            self.pass_clear_since = None
            self.pass_progress_start = self.progress_accum
            self.pass_had_collision = collision_now
        if self.pass_candidate and collision_now:
            self.pass_had_collision = True
        pass_progress_start = self.progress_accum if self.pass_progress_start is None else self.pass_progress_start
        ego_progress_since_candidate = self.progress_accum - pass_progress_start
        ego_moved_for_pass = ego_progress_since_candidate >= self.min_overtake_ego_progress_m
        if self.pass_candidate and clear_after_pass:
            if self.pass_clear_since is None:
                self.pass_clear_since = now
            elif (
                now - self.pass_clear_since >= self.overtake_hold_sec
                and not self.pass_had_collision
                and ego_moved_for_pass
            ):
                self.overtakes += 1
                self.pass_candidate = False
                self.pass_clear_since = None
                self.pass_progress_start = None
        elif self.pass_candidate and not near_pass_region and ego_behind_gap > 8.0:
            self.pass_candidate = False
            self.pass_clear_since = None
            self.pass_progress_start = None

    def update_progress(self, ego):
        if self.progress_start is None:
            self.progress_start = ego.progress
            self.progress_last = ego.progress
            self.last_progress_delta = 0.0
            return
        ds = self.track.signed_progress_jump(self.progress_last, ego.progress)
        self.last_progress_delta = max(ds, 0.0) if abs(ds) < 0.5 * self.track.total_length else 0.0
        if abs(ds) < 0.5 * self.track.total_length:
            self.progress_accum += max(ds, 0.0)
        self.progress_last = ego.progress

    def update_stuck_recovery(self, now: float, ego, collision_now: bool):
        if not (self.collision_recovery_reset_enabled and self.stuck_recovery_reset_enabled):
            self.stuck_since = None
            return
        if now - self.start_wall < self.stuck_recovery_start_grace_sec:
            self.stuck_since = None
            return
        if collision_now:
            self.stuck_since = None
            return
        if now - self.last_stuck_recovery_time < self.stuck_recovery_cooldown_sec:
            return
        stuck_like = (
            abs(ego.speed) <= self.stuck_recovery_speed_threshold
            and self.last_progress_delta <= self.stuck_recovery_progress_epsilon
            and self.last_throttle >= self.stuck_recovery_min_throttle
        )
        if not stuck_like:
            self.stuck_since = None
            return
        if self.stuck_since is None:
            self.stuck_since = now
            return
        if now - self.stuck_since >= self.stuck_recovery_after_sec:
            if self.publish_recovery_reset(now):
                self.stuck_recovery_resets += 1
                self.last_stuck_recovery_time = now
            self.stuck_since = None

    def update_boundary_trap_recovery(self, now: float, ego, status, collision_now: bool):
        if not (self.collision_recovery_reset_enabled and self.boundary_trap_recovery_enabled):
            self.boundary_trap_since = None
            return
        if now - self.start_wall < self.stuck_recovery_start_grace_sec:
            self.boundary_trap_since = None
            return
        if collision_now:
            self.boundary_trap_since = None
            return
        if now - self.last_recovery_reset_time < self.boundary_trap_recovery_cooldown_sec:
            return
        if now - self.last_boundary_trap_recovery_time < self.boundary_trap_recovery_cooldown_sec:
            return

        hard_boundary_stop = (
            status.get("boundary_reject", "") == "hard"
            and abs(ego.speed) <= self.boundary_trap_speed_threshold
            and self.last_progress_delta <= self.boundary_trap_progress_epsilon
            and abs(self.last_throttle) <= 1e-3
        )
        if not hard_boundary_stop:
            self.boundary_trap_since = None
            return
        if self.boundary_trap_since is None:
            self.boundary_trap_since = now
            return
        if now - self.boundary_trap_since >= self.boundary_trap_recovery_after_sec:
            if self.publish_recovery_reset(now):
                self.boundary_trap_recovery_resets += 1
                self.last_boundary_trap_recovery_time = now
            self.boundary_trap_since = None

    def update_smoothness(self):
        command = (self.last_throttle, self.last_steering)
        if self.last_command is not None:
            self.command_smoothness += (command[0] - self.last_command[0]) ** 2 + (command[1] - self.last_command[1]) ** 2
        self.last_command = command

    def finish(self):
        if self.finished:
            return
        self.finished = True
        self.publish_stop_commands()
        summary = self.summary()
        self.write_outputs(summary)
        min_distance = summary["min_ego_ghost_distance_m"]
        min_distance_text = "n/a" if min_distance is None else f"{min_distance:.3f}"
        self.get_logger().info(
            "Benchmark complete: "
            f"planner={self.planner_type} overtakes={summary['overtakes']} "
            f"ghost_collisions={summary['ghost_collisions']} wall_events={summary['wall_respawn_events']} "
            f"min_distance={min_distance_text} valid_run={int(summary['valid_run'])}"
        )
        self.get_logger().info(f"Summary JSON: {self.json_path}")
        self.get_logger().info(f"Timeseries CSV: {self.csv_path}")
        if not summary["valid_run"]:
            self.get_logger().warning(f"Benchmark result marked invalid: {summary['invalid_reason']}")
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)

    def publish_stop_commands(self):
        throttle = Float32()
        steering = Float32()
        throttle.data = 0.0
        steering.data = 0.0
        for _ in range(20):
            self.throttle_pub.publish(throttle)
            self.steering_pub.publish(steering)
            time.sleep(0.02)

    def publish_initial_reset(self):
        reset = Bool()
        throttle = Float32()
        steering = Float32()
        throttle.data = 0.0
        steering.data = 0.0
        repeats = max(1, self.initial_reset_repeats)
        pulse_sec = max(0.0, self.initial_reset_pulse_sec)
        between_sec = max(0.0, self.initial_reset_between_sec)
        for _ in range(repeats):
            reset.data = True
            end = time.time() + pulse_sec
            while time.time() < end:
                self.reset_pub.publish(reset)
                self.throttle_pub.publish(throttle)
                self.steering_pub.publish(steering)
                time.sleep(0.02)
            reset.data = False
            end = time.time() + between_sec
            while time.time() < end:
                self.reset_pub.publish(reset)
                self.throttle_pub.publish(throttle)
                self.steering_pub.publish(steering)
                time.sleep(0.02)
        reset.data = False
        for _ in range(10):
            self.reset_pub.publish(reset)
            self.throttle_pub.publish(throttle)
            self.steering_pub.publish(steering)
            time.sleep(0.02)

    def maybe_publish_collision_recovery(self, now: float):
        if not self.collision_recovery_reset_enabled:
            return
        if now - self.last_recovery_reset_time < self.collision_recovery_cooldown_sec:
            return
        if self.publish_recovery_reset(now):
            self.collision_recovery_resets += 1

    def publish_recovery_reset(self, now: float) -> bool:
        self.last_recovery_reset_time = now
        self.ignore_wall_detection_until = now + max(0.0, self.collision_recovery_wall_ignore_sec)
        self.pass_candidate = False
        self.pass_clear_since = None
        self.pass_progress_start = None
        self.pass_had_collision = False
        self.in_collision = False
        self.in_near_miss = False
        self.stuck_since = None
        self.boundary_trap_since = None
        self.last_ego_xy = None
        self.last_ego_s = None
        reset = Bool()
        reset.data = True
        self.reset_pub.publish(reset)
        stop_until = time.time() + max(0.0, self.collision_recovery_stop_sec)
        throttle = Float32()
        steering = Float32()
        throttle.data = 0.0
        steering.data = 0.0
        while time.time() < stop_until:
            self.throttle_pub.publish(throttle)
            self.steering_pub.publish(steering)
            time.sleep(0.02)
        reset.data = False
        self.reset_pub.publish(reset)
        return True

    def summary(self):
        elapsed = max(time.time() - self.start_wall, 1e-6)
        avg_clearance = self.distance_sum / max(self.distance_count, 1)
        mean_speed = self.progress_accum / elapsed
        latency_values = [row["latency_ms"] for row in self.samples]
        valid_run, invalid_reason = self.validity()
        return {
            "planner_type": self.planner_type,
            "duration_sec": elapsed,
            "valid_run": valid_run,
            "invalid_reason": invalid_reason,
            "samples": len(self.samples),
            "overtakes": self.overtakes,
            "ghost_collisions": self.collision_events,
            "near_misses": self.near_miss_events,
            "wall_respawn_events": self.wall_events,
            "collision_recovery_resets": self.collision_recovery_resets,
            "stuck_recovery_resets": self.stuck_recovery_resets,
            "boundary_trap_recovery_resets": self.boundary_trap_recovery_resets,
            "min_ego_ghost_distance_m": self.min_distance if self.min_distance < float("inf") else None,
            "average_ego_ghost_distance_m": avg_clearance,
            "time_below_near_miss_distance_sec": self.low_margin_time,
            "progress_m": self.progress_accum,
            "laps_equivalent": self.progress_accum / max(self.track.total_length, 1e-6),
            "mean_progress_speed_mps": mean_speed,
            "command_smoothness": self.command_smoothness,
            "mean_planner_latency_ms": sum(latency_values) / max(len(latency_values), 1),
            "max_planner_latency_ms": max(latency_values) if latency_values else 0.0,
            "controller_active_samples": self.active_samples,
            "controller_active_time_sec": self.active_time,
            "controller_phase_counts": dict(sorted(self.phase_counts.items())),
            "controller_mode_counts": dict(sorted(self.mode_counts.items())),
            "opponent_guard_samples": self.opponent_guard_samples,
            "boundary_guard_samples": self.boundary_guard_samples,
            "active_keepout_samples": self.active_keepout_samples,
            "pass_close_hold_samples": self.pass_close_hold_samples,
            "active_close_coast_samples": self.active_close_coast_samples,
            "return_overlap_crawl_samples": self.return_overlap_crawl_samples,
            "mppi_return_nominal_hold_samples": self.mppi_return_nominal_hold_samples,
            "mppi_return_crawl_suppress_samples": self.mppi_return_crawl_suppress_samples,
            "wrap_behind_escape_samples": self.wrap_behind_escape_samples,
            "brake_guard_samples": self.brake_guard_samples,
            "collision_distance_m": self.collision_distance,
            "near_miss_distance_m": self.near_miss_distance,
            "initial_reset_enabled": self.initial_reset_enabled,
            "initial_reset_pulse_sec": self.initial_reset_pulse_sec,
            "initial_reset_repeats": self.initial_reset_repeats,
            "initial_reset_between_sec": self.initial_reset_between_sec,
            "startup_warmup_enabled": self.startup_warmup_enabled,
            "startup_warmup_timeout_sec": self.startup_warmup_timeout_sec,
            "startup_warmup_failed": self.startup_failed,
            "boundary_trap_recovery_enabled": self.boundary_trap_recovery_enabled,
            "boundary_trap_recovery_after_sec": self.boundary_trap_recovery_after_sec,
            "boundary_trap_recovery_cooldown_sec": self.boundary_trap_recovery_cooldown_sec,
            "min_valid_progress_m": self.min_valid_progress_m,
            "min_overtake_ego_progress_m": self.min_overtake_ego_progress_m,
            "csv_path": str(self.csv_path),
        }

    def validity(self):
        if getattr(self, "startup_failed", False):
            return False, "startup_warmup_timeout"
        if not self.samples:
            return False, "missing_ego_or_opponent_samples"
        if self.progress_accum < self.min_valid_progress_m:
            return False, "ego_progress_below_min"
        return True, ""

    def write_outputs(self, summary):
        with open(self.csv_path, "w", newline="") as f:
            fields = [
                "time_sec",
                "ego_x",
                "ego_y",
                "ego_s",
                "ego_speed",
                "opponent_x",
                "opponent_y",
                "opponent_s",
                "distance",
                "forward_gap",
                "throttle",
                "steering",
                "latency_ms",
                "collision",
                "near_miss",
                "controller_mode",
                "controller_phase",
                "controller_active",
                "controller_reason",
                "target_offset",
                "wall_margin",
                "left_margin",
                "right_margin",
                "boundary_reject",
                "lateral_setup",
                "active_keepout",
                "pass_close_hold",
                "active_close_coast",
                "return_overlap_crawl",
                "mppi_return_nominal_hold",
                "mppi_return_crawl_suppress",
                "wrap_behind_escape",
                "brake_guard",
                "opponent_distance_status",
                "opponent_lateral_sep",
                "opponent_guard",
                "collision_recovery_resets",
                "stuck_recovery_resets",
                "boundary_trap_recovery_resets",
            ]
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(self.samples)
        with open(self.json_path, "w") as f:
            json.dump(summary, f, indent=2, sort_keys=True)


def main(args=None):
    rclpy.init(args=args)
    node = BenchmarkMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.finish()
        node.destroy_node()
        sys.exit(0)


if __name__ == "__main__":
    main()
