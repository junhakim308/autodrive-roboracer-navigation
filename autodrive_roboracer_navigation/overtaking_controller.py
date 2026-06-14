#!/usr/bin/env python3

from dataclasses import replace
import math
import time
from pathlib import Path
from typing import Optional

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String
from visualization_msgs.msg import Marker, MarkerArray

from .overtake_common import (
    DEFAULT_INNER_WALL,
    DEFAULT_OUTER_WALL,
    OvertakeStateMachine,
    PlannerConfig,
    ProgressEstimator,
    TrackModel,
    load_boundary_profile_if_available,
    distance_xy,
    predict_opponent,
    pure_pursuit_command,
    waypoint_pure_pursuit_command,
)
from .overtake_planners import make_planner
from .waypoint_io import DEFAULT_WAYPOINTS, load_waypoints, read_xy_csv, yaw_from_quaternion


class OvertakingController(Node):
    def __init__(self):
        super().__init__("overtaking_controller")
        self.declare_parameter("planner_type", "mppi")
        self.declare_parameter("vehicle_id", 1)
        self.declare_parameter("waypoint_csv", str(DEFAULT_WAYPOINTS))
        self.declare_parameter("ego_odom_topic", "/autodrive/roboracer_1/odom")
        self.declare_parameter("opponent_odom_topic", "/opponent/odom")
        self.declare_parameter("ghost_speed", 0.75)
        self.declare_parameter("publish_hz", 20.0)
        self.declare_parameter("startup_hold_sec", 1.0)
        self.declare_parameter("horizon_steps", 16)
        self.declare_parameter("dt", 0.1)
        self.declare_parameter("target_throttle", 0.04)
        self.declare_parameter("min_throttle", 0.0)
        self.declare_parameter("max_throttle", 0.08)
        self.declare_parameter("normal_target_throttle", 0.12)
        self.declare_parameter("normal_min_throttle", 0.08)
        self.declare_parameter("normal_max_throttle", 0.45)
        self.declare_parameter("normal_low_speed_throttle_floor", 0.12)
        self.declare_parameter("normal_low_speed_floor_speed", 0.25)
        self.declare_parameter("lane_offset", 0.30)
        self.declare_parameter("pass_clearance", 0.16)
        self.declare_parameter("inner_wall_csv", str(DEFAULT_INNER_WALL))
        self.declare_parameter("outer_wall_csv", str(DEFAULT_OUTER_WALL))
        self.declare_parameter("vehicle_half_width", 0.14)
        self.declare_parameter("wall_safety_margin", 0.005)
        self.declare_parameter("wall_hard_margin", 0.0)
        self.declare_parameter("wall_soft_margin", 0.08)
        self.declare_parameter("boundary_soft_guard_active_only", True)
        self.declare_parameter("wall_soft_weight", 20.0)
        self.declare_parameter("wall_collision_cost", 20000.0)
        self.declare_parameter("overtake_wall_margin", 0.0)
        self.declare_parameter("overtake_feasibility_extra_distance", 0.0)
        self.declare_parameter("overtake_feasibility_step", 0.25)
        self.declare_parameter("trigger_gap", 4.0)
        self.declare_parameter("trigger_min_gap", 0.18)
        self.declare_parameter("pass_abort_gap", 0.24)
        self.declare_parameter("closing_speed_margin", 0.01)
        self.declare_parameter("pass_clearance_s", 0.22)
        self.declare_parameter("trailing_prepare_time", 1.0)
        self.declare_parameter("prepare_ramp_time", 0.5)
        self.declare_parameter("prepare_hold_time", 0.6)
        self.declare_parameter("passing_timeout", 6.0)
        self.declare_parameter("return_ramp_time", 1.0)
        self.declare_parameter("return_gap_timeout", 2.5)
        self.declare_parameter("success_hold_time", 0.8)
        self.declare_parameter("success_cooldown_time", 1.5)
        self.declare_parameter("lateral_offset_tolerance", 0.06)
        self.declare_parameter("opponent_collision_distance", 0.14)
        self.declare_parameter("opponent_soft_distance", 2.5)
        self.declare_parameter("opponent_brake_throttle", -0.25)
        self.declare_parameter("opponent_brake_min_ratio", 0.25)
        self.declare_parameter("brake_release_speed", 0.08)
        self.declare_parameter("allow_reverse", False)
        self.declare_parameter("opponent_hard_stop_distance", 0.18)
        self.declare_parameter("active_opponent_hard_stop_distance", 0.18)
        self.declare_parameter("active_released_hard_stop_distance", 0.15)
        self.declare_parameter("active_release_lateral_offset", 0.23)
        self.declare_parameter("active_side_by_side_crawl_throttle", 0.015)
        self.declare_parameter("active_side_by_side_min_distance", 0.17)
        self.declare_parameter("opponent_hard_stop_extra_distance", 0.01)
        self.declare_parameter("active_side_by_side_extra_distance", 0.01)
        self.declare_parameter("return_merge_guard_gap", 0.55)
        self.declare_parameter("return_merge_guard_distance", 0.24)
        self.declare_parameter("return_overlap_crawl_throttle", 0.025)
        self.declare_parameter("mpcc_return_overlap_crawl_throttle", 0.0)
        self.declare_parameter("mppi_return_nominal_close_hold_enabled", False)
        self.declare_parameter("mppi_return_nominal_close_hold_distance", 0.22)
        self.declare_parameter("mppi_return_nominal_close_hold_gap", 0.35)
        self.declare_parameter("mppi_return_nominal_close_hold_lateral_sep", 0.24)
        self.declare_parameter("mppi_return_nominal_close_hold_min_speed", 0.10)
        self.declare_parameter("mppi_return_nominal_close_hold_throttle_cap", 0.0)
        self.declare_parameter("mppi_return_brake_guard_crawl_suppress_enabled", False)
        self.declare_parameter("mppi_return_brake_guard_crawl_suppress_distance", 0.20)
        self.declare_parameter("active_keepout_distance", 0.0)
        self.declare_parameter("active_keepout_lateral_sep", 0.45)
        self.declare_parameter("active_keepout_throttle_cap", 0.0)
        self.declare_parameter("mpcc_active_keepout_distance", 0.45)
        self.declare_parameter("mpcc_active_keepout_lateral_sep", 0.50)
        self.declare_parameter("active_close_coast_distance", 0.65)
        self.declare_parameter("active_close_coast_gap", 0.75)
        self.declare_parameter("active_close_coast_lateral_sep", 0.24)
        self.declare_parameter("active_close_coast_throttle_cap", 0.0)
        self.declare_parameter("mppi_active_close_coast_distance", 1.15)
        self.declare_parameter("mppi_active_close_coast_gap", 1.0)
        self.declare_parameter("mppi_pass_close_hold_enabled", True)
        self.declare_parameter("mppi_pass_close_hold_gap", 0.35)
        self.declare_parameter("mppi_pass_close_hold_lateral_sep", 0.38)
        self.declare_parameter("mppi_pass_close_hold_distance", 0.65)
        self.declare_parameter("mppi_pass_close_hold_throttle_cap", 0.0)
        self.declare_parameter("active_close_lookahead", 0.65)
        self.declare_parameter("active_close_steering_gain", 1.4)
        self.declare_parameter("wrap_behind_escape_distance", 0.75)
        self.declare_parameter("wrap_behind_escape_throttle", 0.18)
        self.declare_parameter("lateral_setup_min_sep", 0.17)
        self.declare_parameter("lateral_setup_distance", 0.55)
        self.declare_parameter("lateral_setup_throttle_cap", 0.0)
        self.declare_parameter("lateral_setup_lookahead", 1.2)
        self.declare_parameter("lateral_setup_steering_gain", 1.0)
        self.declare_parameter("prepare_close_throttle_cap", 0.04)
        self.declare_parameter("prepare_close_distance", 1.10)
        self.declare_parameter("prepare_close_lateral_sep", 0.16)
        self.declare_parameter("mpcc_prepare_abort_hold_enabled", False)
        self.declare_parameter("mpcc_prepare_abort_hold_distance", 0.65)
        self.declare_parameter("mpcc_prepare_abort_hold_lateral_sep", 0.45)
        self.declare_parameter("mppi_prepare_ramp_time", 0.5)
        self.declare_parameter("mppi_prepare_hold_time", 0.6)
        self.declare_parameter("mppi_prepare_close_throttle_cap", 0.04)
        self.declare_parameter("mppi_prepare_close_lateral_sep", 0.16)
        self.declare_parameter("mpcc_pass_close_hold_enabled", False)
        self.declare_parameter("mpcc_pass_close_hold_gap", 0.55)
        self.declare_parameter("mpcc_pass_close_hold_lateral_sep", 0.42)
        self.declare_parameter("mpcc_pass_close_hold_distance", 0.65)
        self.declare_parameter("mpcc_pass_close_hold_throttle_cap", 0.0)
        self.declare_parameter("opponent_guard_lookahead", 1.2)
        self.declare_parameter("opponent_guard_steering_gain", 1.0)
        self.declare_parameter("trailing_follow_throttle", 0.045)
        self.declare_parameter("active_min_throttle", 0.025)
        self.declare_parameter("passing_safe_min_throttle", 0.0)
        self.declare_parameter("passing_boost_min_distance", 0.28)
        self.declare_parameter("boundary_recovery_throttle_scale", 0.35)
        self.declare_parameter("boundary_recovery_offset", 0.18)
        self.declare_parameter("boundary_recovery_lookahead", 0.65)
        self.declare_parameter("boundary_recovery_steering_gain", 1.4)
        self.declare_parameter("mpcc_contour_weight", 5.0)
        self.declare_parameter("mpcc_lag_weight", 0.8)
        self.declare_parameter("mpcc_speed_weight", 0.4)
        self.declare_parameter("mpcc_progress_weight", 0.7)
        self.declare_parameter("mpcc_control_weight", 0.08)
        self.declare_parameter("mpcc_control_rate_weight", 0.18)
        self.declare_parameter("mpcc_obstacle_slack_weight", 80.0)
        self.declare_parameter("opponent_planning_clearance_margin", 0.005)
        self.declare_parameter("mppi_progress_weight", 0.45)
        self.declare_parameter("mppi_pass_ahead_weight", 0.35)
        self.declare_parameter("mppi_close_safety_enabled", False)
        self.declare_parameter("mppi_close_safety_distance", 0.75)
        self.declare_parameter("mppi_close_safety_gap", 1.0)
        self.declare_parameter("mppi_close_safety_lateral_sep", 0.32)
        self.declare_parameter("lookahead_distance", 1.2)
        self.declare_parameter("steering_gain", 1.0)
        self.declare_parameter("curvature_slowdown_gain", 2.0)
        self.declare_parameter("forced_side", 0)
        self.declare_parameter("visualize_rollouts", True)
        self.declare_parameter("rollout_marker_topic", "/overtake/mppi_rollouts")
        self.declare_parameter("visualize_walls", False)
        self.declare_parameter("wall_marker_topic", "/overtake/wall_boundaries")
        self.declare_parameter("frame_id", "map")

        self.vehicle_id = int(self.get_parameter("vehicle_id").value)
        self.planner_type = str(self.get_parameter("planner_type").value).lower()
        self.ghost_speed = float(self.get_parameter("ghost_speed").value)
        self.forced_side = int(self.get_parameter("forced_side").value)
        self.opponent_soft_distance = float(self.get_parameter("opponent_soft_distance").value)
        self.opponent_brake_throttle = float(self.get_parameter("opponent_brake_throttle").value)
        self.opponent_brake_min_ratio = float(self.get_parameter("opponent_brake_min_ratio").value)
        self.brake_release_speed = float(self.get_parameter("brake_release_speed").value)
        self.wall_hard_margin = float(self.get_parameter("wall_hard_margin").value)
        self.allow_reverse = bool(self.get_parameter("allow_reverse").value)
        self.opponent_hard_stop_distance = float(self.get_parameter("opponent_hard_stop_distance").value)
        self.active_opponent_hard_stop_distance = float(self.get_parameter("active_opponent_hard_stop_distance").value)
        self.active_released_hard_stop_distance = float(self.get_parameter("active_released_hard_stop_distance").value)
        self.active_release_lateral_offset = float(self.get_parameter("active_release_lateral_offset").value)
        self.active_side_by_side_crawl_throttle = float(self.get_parameter("active_side_by_side_crawl_throttle").value)
        self.active_side_by_side_min_distance = float(self.get_parameter("active_side_by_side_min_distance").value)
        self.opponent_hard_stop_extra_distance = float(self.get_parameter("opponent_hard_stop_extra_distance").value)
        self.active_side_by_side_extra_distance = float(self.get_parameter("active_side_by_side_extra_distance").value)
        self.return_merge_guard_gap = float(self.get_parameter("return_merge_guard_gap").value)
        self.return_merge_guard_distance = float(self.get_parameter("return_merge_guard_distance").value)
        self.return_overlap_crawl_throttle = float(self.get_parameter("return_overlap_crawl_throttle").value)
        self.mpcc_return_overlap_crawl_throttle = float(
            self.get_parameter("mpcc_return_overlap_crawl_throttle").value
        )
        self.mppi_return_nominal_close_hold_enabled = bool(
            self.get_parameter("mppi_return_nominal_close_hold_enabled").value
        )
        self.mppi_return_nominal_close_hold_distance = float(
            self.get_parameter("mppi_return_nominal_close_hold_distance").value
        )
        self.mppi_return_nominal_close_hold_gap = float(
            self.get_parameter("mppi_return_nominal_close_hold_gap").value
        )
        self.mppi_return_nominal_close_hold_lateral_sep = float(
            self.get_parameter("mppi_return_nominal_close_hold_lateral_sep").value
        )
        self.mppi_return_nominal_close_hold_min_speed = float(
            self.get_parameter("mppi_return_nominal_close_hold_min_speed").value
        )
        self.mppi_return_nominal_close_hold_throttle_cap = float(
            self.get_parameter("mppi_return_nominal_close_hold_throttle_cap").value
        )
        self.mppi_return_brake_guard_crawl_suppress_enabled = bool(
            self.get_parameter("mppi_return_brake_guard_crawl_suppress_enabled").value
        )
        self.mppi_return_brake_guard_crawl_suppress_distance = float(
            self.get_parameter("mppi_return_brake_guard_crawl_suppress_distance").value
        )
        self.active_keepout_distance = float(self.get_parameter("active_keepout_distance").value)
        self.active_keepout_lateral_sep = float(self.get_parameter("active_keepout_lateral_sep").value)
        self.active_keepout_throttle_cap = float(self.get_parameter("active_keepout_throttle_cap").value)
        self.mpcc_active_keepout_distance = float(self.get_parameter("mpcc_active_keepout_distance").value)
        self.mpcc_active_keepout_lateral_sep = float(self.get_parameter("mpcc_active_keepout_lateral_sep").value)
        self.active_close_coast_distance = float(self.get_parameter("active_close_coast_distance").value)
        self.active_close_coast_gap = float(self.get_parameter("active_close_coast_gap").value)
        self.active_close_coast_lateral_sep = float(self.get_parameter("active_close_coast_lateral_sep").value)
        self.active_close_coast_throttle_cap = float(self.get_parameter("active_close_coast_throttle_cap").value)
        self.mppi_active_close_coast_distance = float(self.get_parameter("mppi_active_close_coast_distance").value)
        self.mppi_active_close_coast_gap = float(self.get_parameter("mppi_active_close_coast_gap").value)
        self.mppi_pass_close_hold_enabled = bool(self.get_parameter("mppi_pass_close_hold_enabled").value)
        self.mppi_pass_close_hold_gap = float(self.get_parameter("mppi_pass_close_hold_gap").value)
        self.mppi_pass_close_hold_lateral_sep = float(self.get_parameter("mppi_pass_close_hold_lateral_sep").value)
        self.mppi_pass_close_hold_distance = float(self.get_parameter("mppi_pass_close_hold_distance").value)
        self.mppi_pass_close_hold_throttle_cap = float(self.get_parameter("mppi_pass_close_hold_throttle_cap").value)
        self.active_close_lookahead = float(self.get_parameter("active_close_lookahead").value)
        self.active_close_steering_gain = float(self.get_parameter("active_close_steering_gain").value)
        self.wrap_behind_escape_distance = float(self.get_parameter("wrap_behind_escape_distance").value)
        self.wrap_behind_escape_throttle = float(self.get_parameter("wrap_behind_escape_throttle").value)
        self.lateral_setup_min_sep = float(self.get_parameter("lateral_setup_min_sep").value)
        self.lateral_setup_distance = float(self.get_parameter("lateral_setup_distance").value)
        self.lateral_setup_throttle_cap = float(self.get_parameter("lateral_setup_throttle_cap").value)
        self.lateral_setup_lookahead = float(self.get_parameter("lateral_setup_lookahead").value)
        self.lateral_setup_steering_gain = float(self.get_parameter("lateral_setup_steering_gain").value)
        self.prepare_close_throttle_cap = float(self.get_parameter("prepare_close_throttle_cap").value)
        self.prepare_close_distance = float(self.get_parameter("prepare_close_distance").value)
        self.prepare_close_lateral_sep = float(self.get_parameter("prepare_close_lateral_sep").value)
        if self.planner_type == "mppi":
            self.prepare_close_throttle_cap = float(self.get_parameter("mppi_prepare_close_throttle_cap").value)
            self.prepare_close_lateral_sep = float(self.get_parameter("mppi_prepare_close_lateral_sep").value)
        self.mpcc_pass_close_hold_enabled = bool(self.get_parameter("mpcc_pass_close_hold_enabled").value)
        self.mpcc_pass_close_hold_gap = float(self.get_parameter("mpcc_pass_close_hold_gap").value)
        self.mpcc_pass_close_hold_lateral_sep = float(self.get_parameter("mpcc_pass_close_hold_lateral_sep").value)
        self.mpcc_pass_close_hold_distance = float(self.get_parameter("mpcc_pass_close_hold_distance").value)
        self.mpcc_pass_close_hold_throttle_cap = float(self.get_parameter("mpcc_pass_close_hold_throttle_cap").value)
        self.opponent_guard_lookahead = float(self.get_parameter("opponent_guard_lookahead").value)
        self.opponent_guard_steering_gain = float(self.get_parameter("opponent_guard_steering_gain").value)
        self.trailing_follow_throttle = float(self.get_parameter("trailing_follow_throttle").value)
        self.active_min_throttle = float(self.get_parameter("active_min_throttle").value)
        self.passing_safe_min_throttle = float(self.get_parameter("passing_safe_min_throttle").value)
        self.normal_low_speed_throttle_floor = float(
            self.get_parameter("normal_low_speed_throttle_floor").value
        )
        self.normal_low_speed_floor_speed = float(self.get_parameter("normal_low_speed_floor_speed").value)
        self.passing_boost_min_distance = float(self.get_parameter("passing_boost_min_distance").value)
        self.boundary_recovery_throttle_scale = float(self.get_parameter("boundary_recovery_throttle_scale").value)
        self.boundary_recovery_offset = float(self.get_parameter("boundary_recovery_offset").value)
        self.boundary_recovery_lookahead = float(self.get_parameter("boundary_recovery_lookahead").value)
        self.boundary_recovery_steering_gain = float(self.get_parameter("boundary_recovery_steering_gain").value)
        self.boundary_soft_guard_active_only = bool(self.get_parameter("boundary_soft_guard_active_only").value)
        self.mppi_close_safety_enabled = bool(self.get_parameter("mppi_close_safety_enabled").value)
        self.mppi_close_safety_distance = float(self.get_parameter("mppi_close_safety_distance").value)
        self.mppi_close_safety_gap = float(self.get_parameter("mppi_close_safety_gap").value)
        self.mppi_close_safety_lateral_sep = float(self.get_parameter("mppi_close_safety_lateral_sep").value)
        inner_wall_csv = str(self.get_parameter("inner_wall_csv").value)
        outer_wall_csv = str(self.get_parameter("outer_wall_csv").value)
        waypoints = load_waypoints(str(self.get_parameter("waypoint_csv").value))
        boundary_profile = load_boundary_profile_if_available(inner_wall_csv, outer_wall_csv, waypoints)
        self.track = TrackModel(waypoints, boundary_profile=boundary_profile)
        self.config = PlannerConfig(
            horizon_steps=int(self.get_parameter("horizon_steps").value),
            dt=float(self.get_parameter("dt").value),
            target_throttle=float(self.get_parameter("target_throttle").value),
            min_throttle=float(self.get_parameter("min_throttle").value),
            max_throttle=float(self.get_parameter("max_throttle").value),
            lane_offset=float(self.get_parameter("lane_offset").value),
            pass_clearance=float(self.get_parameter("pass_clearance").value),
            vehicle_half_width=float(self.get_parameter("vehicle_half_width").value),
            wall_safety_margin=float(self.get_parameter("wall_safety_margin").value),
            wall_soft_margin=float(self.get_parameter("wall_soft_margin").value),
            wall_soft_weight=float(self.get_parameter("wall_soft_weight").value),
            wall_collision_cost=float(self.get_parameter("wall_collision_cost").value),
            overtake_wall_margin=float(self.get_parameter("overtake_wall_margin").value),
            overtake_feasibility_extra_distance=float(self.get_parameter("overtake_feasibility_extra_distance").value),
            overtake_feasibility_step=float(self.get_parameter("overtake_feasibility_step").value),
            trigger_gap=float(self.get_parameter("trigger_gap").value),
            trigger_min_gap=float(self.get_parameter("trigger_min_gap").value),
            pass_abort_gap=float(self.get_parameter("pass_abort_gap").value),
            closing_speed_margin=float(self.get_parameter("closing_speed_margin").value),
            pass_clearance_s=float(self.get_parameter("pass_clearance_s").value),
            trailing_prepare_time=float(self.get_parameter("trailing_prepare_time").value),
            prepare_ramp_time=float(self.get_parameter("prepare_ramp_time").value),
            prepare_hold_time=float(self.get_parameter("prepare_hold_time").value),
            passing_timeout=float(self.get_parameter("passing_timeout").value),
            return_ramp_time=float(self.get_parameter("return_ramp_time").value),
            return_merge_guard_gap=float(self.get_parameter("return_merge_guard_gap").value),
            return_gap_timeout=float(self.get_parameter("return_gap_timeout").value),
            success_hold_time=float(self.get_parameter("success_hold_time").value),
            success_cooldown_time=float(self.get_parameter("success_cooldown_time").value),
            lateral_offset_tolerance=float(self.get_parameter("lateral_offset_tolerance").value),
            opponent_collision_distance=float(self.get_parameter("opponent_collision_distance").value),
            lookahead_distance=float(self.get_parameter("lookahead_distance").value),
            steering_gain=float(self.get_parameter("steering_gain").value),
            curvature_slowdown_gain=float(self.get_parameter("curvature_slowdown_gain").value),
            mpcc_contour_weight=float(self.get_parameter("mpcc_contour_weight").value),
            mpcc_lag_weight=float(self.get_parameter("mpcc_lag_weight").value),
            mpcc_speed_weight=float(self.get_parameter("mpcc_speed_weight").value),
            mpcc_progress_weight=float(self.get_parameter("mpcc_progress_weight").value),
            mpcc_control_weight=float(self.get_parameter("mpcc_control_weight").value),
            mpcc_control_rate_weight=float(self.get_parameter("mpcc_control_rate_weight").value),
            mpcc_obstacle_slack_weight=float(self.get_parameter("mpcc_obstacle_slack_weight").value),
            opponent_planning_clearance_margin=float(self.get_parameter("opponent_planning_clearance_margin").value),
            mppi_progress_weight=float(self.get_parameter("mppi_progress_weight").value),
            mppi_pass_ahead_weight=float(self.get_parameter("mppi_pass_ahead_weight").value),
        )
        if self.planner_type == "mppi":
            self.config = replace(
                self.config,
                prepare_ramp_time=float(self.get_parameter("mppi_prepare_ramp_time").value),
                prepare_hold_time=float(self.get_parameter("mppi_prepare_hold_time").value),
            )
        if self.planner_type == "mpcc":
            self.config = replace(
                self.config,
                prepare_abort_hold_enabled=bool(self.get_parameter("mpcc_prepare_abort_hold_enabled").value),
                prepare_abort_hold_distance=float(self.get_parameter("mpcc_prepare_abort_hold_distance").value),
                prepare_abort_hold_lateral_sep=float(self.get_parameter("mpcc_prepare_abort_hold_lateral_sep").value),
            )
        self.normal_config = replace(
            self.config,
            target_throttle=float(self.get_parameter("normal_target_throttle").value),
            min_throttle=float(self.get_parameter("normal_min_throttle").value),
            max_throttle=float(self.get_parameter("normal_max_throttle").value),
        )
        self.planner = make_planner(self.planner_type, self.track, self.config)
        self.safety_planner = (
            make_planner("mpcc", self.track, self.config)
            if self.planner_type == "mppi" and self.mppi_close_safety_enabled
            else None
        )
        self.overtake_state = OvertakeStateMachine()
        self.ego_estimator = ProgressEstimator(self.track)
        self.opponent_estimator = ProgressEstimator(self.track)
        self.latest_ego = None
        self.latest_opponent = None
        self.enabled = True
        self.startup_hold_sec = float(self.get_parameter("startup_hold_sec").value)
        self.startup_hold_until = time.time() + max(0.0, self.startup_hold_sec)
        self.visualize_rollouts = bool(self.get_parameter("visualize_rollouts").value)
        self.visualize_walls = bool(self.get_parameter("visualize_walls").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.inner_wall_points = self.load_wall_points(inner_wall_csv)
        self.outer_wall_points = self.load_wall_points(outer_wall_csv)

        prefix = f"/autodrive/roboracer_{self.vehicle_id}"
        self.throttle_pub = self.create_publisher(Float32, f"{prefix}/throttle_command", 1)
        self.steering_pub = self.create_publisher(Float32, f"{prefix}/steering_command", 1)
        self.status_pub = self.create_publisher(String, "/overtake/status", 10)
        self.latency_pub = self.create_publisher(Float32, "/overtake/planner_latency_ms", 10)
        self.rollout_pub = self.create_publisher(
            MarkerArray,
            str(self.get_parameter("rollout_marker_topic").value),
            1,
        )
        self.wall_pub = self.create_publisher(
            MarkerArray,
            str(self.get_parameter("wall_marker_topic").value),
            1,
        )
        self.create_subscription(Odometry, str(self.get_parameter("ego_odom_topic").value), self.ego_cb, 10)
        self.create_subscription(Odometry, str(self.get_parameter("opponent_odom_topic").value), self.opponent_cb, 10)
        self.create_subscription(Bool, "/autodrive/reset_command", self.reset_cb, 10)
        self.timer = self.create_timer(1.0 / float(self.get_parameter("publish_hz").value), self.control_step)
        if self.visualize_walls:
            self.wall_timer = self.create_timer(1.0, self.publish_wall_markers)
        self.get_logger().info(f"Started overtaking_controller with planner_type={self.planner_type}")
        if boundary_profile is None:
            self.get_logger().warn("Wall boundary checks disabled: inner_wall_csv/outer_wall_csv were not found or not set")
        else:
            self.get_logger().info(
                f"Side-specific wall boundary checks enabled with {len(boundary_profile.s)} samples "
                f"from inner_wall_csv={inner_wall_csv} outer_wall_csv={outer_wall_csv}"
            )

    def load_wall_points(self, csv_path: str):
        if not csv_path or not Path(csv_path).is_file():
            return []
        try:
            return read_xy_csv(csv_path)
        except Exception as exc:
            self.get_logger().warn(f"Failed to load wall marker points from {csv_path}: {exc}")
            return []

    def ego_cb(self, msg: Odometry):
        pose = msg.pose.pose
        yaw = yaw_from_quaternion(pose.orientation)
        speed = msg.twist.twist.linear.x
        self.latest_ego = self.ego_estimator.update(pose.position.x, pose.position.y, yaw, time.time(), speed)

    def opponent_cb(self, msg: Odometry):
        pose = msg.pose.pose
        yaw = yaw_from_quaternion(pose.orientation)
        speed = msg.twist.twist.linear.x
        self.latest_opponent = self.opponent_estimator.update(pose.position.x, pose.position.y, yaw, time.time(), speed)

    def reset_cb(self, msg: Bool):
        if msg.data:
            self.planner.last_command[:] = [0.0, 0.0]
            if self.safety_planner is not None:
                self.safety_planner.last_command[:] = [0.0, 0.0]
            self.overtake_state.reset()
            self.startup_hold_until = time.time() + max(0.0, self.startup_hold_sec)

    def control_step(self):
        if not self.enabled or self.latest_ego is None or self.latest_opponent is None:
            self.publish_command(0.0, 0.0)
            return
        now = time.time()
        if now < self.startup_hold_until:
            _, steering = waypoint_pure_pursuit_command(self.track, self.latest_ego, self.normal_config)
            self.publish_command(0.0, steering)
            status = String()
            status.data = (
                "planner=pure_pursuit phase=STARTUP_HOLD active=0 side=0 "
                "reason=startup_hold target_offset=0.00 forward_gap=0.00 ahead_gap=0.00 "
                f"throttle=0.00 steering={steering:.2f}"
            )
            self.status_pub.publish(status)
            latency = Float32()
            latency.data = 0.0
            self.latency_pub.publish(latency)
            return
        decision = self.overtake_state.update(
            self.track,
            self.latest_ego,
            self.latest_opponent,
            self.config,
            self.ghost_speed,
            forced_side=self.forced_side,
            now=now,
        )
        prediction = predict_opponent(
            self.track,
            self.latest_opponent,
            self.ghost_speed,
            self.config.horizon_steps,
            self.config.dt,
        )
        opponent_distance = distance_xy(
            (self.latest_ego.x, self.latest_ego.y),
            (self.latest_opponent.x, self.latest_opponent.y),
        )
        opponent_pose = self.track.sample(self.latest_opponent.progress)
        dx_opp = self.latest_ego.x - self.latest_opponent.x
        dy_opp = self.latest_ego.y - self.latest_opponent.y
        opponent_lateral_sep = abs(
            -math.sin(opponent_pose.yaw) * dx_opp
            + math.cos(opponent_pose.yaw) * dy_opp
        )
        close_safety_needed = (
            self.safety_planner is not None
            and self.mppi_close_safety_enabled
            and decision.active
            and decision.phase in ("PASSING", "RETURN")
            and decision.forward_gap <= self.mppi_close_safety_gap
            and opponent_distance <= self.mppi_close_safety_distance
            and opponent_lateral_sep < self.mppi_close_safety_lateral_sep
        )
        plan_start = time.perf_counter()
        result = None
        debug_result = None
        if decision.active:
            planner = self.safety_planner if close_safety_needed else self.planner
            result = planner.plan(self.latest_ego, self.latest_opponent, prediction, decision)
            throttle = result.throttle
            steering = result.steering
            mode = "mppi_mpcc_safety" if close_safety_needed else result.mode
            latency_ms = result.solve_time_ms
            fallback = int(result.used_fallback)
            debug_result = result
        else:
            throttle, steering = waypoint_pure_pursuit_command(self.track, self.latest_ego, self.normal_config)
            mode = "pure_pursuit"
            latency_ms = (time.perf_counter() - plan_start) * 1000.0
            fallback = 0
        wall_guard_text = ""
        wall = None
        opponent_guard_text = ""
        active_floor_text = ""
        passing_boost_text = ""
        lateral_setup_text = ""
        prepare_close_text = ""
        prepare_abort_hold_text = ""
        active_keepout_text = ""
        active_close_coast_text = ""
        pass_close_hold_text = ""
        normal_start_floor_text = ""
        wrap_behind_escape_text = ""
        reverse_clamp_text = ""
        brake_text = ""
        return_overlap_crawl_text = ""
        mppi_return_nominal_hold_text = ""
        mppi_return_crawl_suppress_text = ""
        if decision.active and throttle >= 0.0:
            throttle_floor = min(self.config.max_throttle, max(self.config.min_throttle, self.active_min_throttle))
            if throttle < throttle_floor:
                throttle = throttle_floor
                active_floor_text = " active_throttle_floor=1"
        elif (
            not decision.active
            and self.latest_ego.speed <= self.normal_low_speed_floor_speed
            and throttle > 0.0
        ):
            throttle_floor = min(
                self.normal_config.max_throttle,
                max(self.normal_config.min_throttle, self.normal_low_speed_throttle_floor),
            )
            if throttle < throttle_floor:
                throttle = throttle_floor
                normal_start_floor_text = " normal_start_floor=1"
        boundary_guard_enabled = True
        opponent_guard_enabled = True
        if self.track.has_boundaries:
            wall = self.track.wall_margin(self.latest_ego.x, self.latest_ego.y, self.config)
            recovery_offset = 0.0
            if wall.left_margin <= wall.right_margin:
                recovery_offset = max(0.0, wall.lateral_error - abs(self.boundary_recovery_offset))
            else:
                recovery_offset = min(0.0, wall.lateral_error + abs(self.boundary_recovery_offset))
            if boundary_guard_enabled and wall.margin < self.wall_hard_margin:
                recovery_config = replace(
                    self.config,
                    lookahead_distance=max(0.25, self.boundary_recovery_lookahead),
                    steering_gain=max(0.1, self.boundary_recovery_steering_gain),
                )
                recovery_throttle, recovery_steering = pure_pursuit_command(
                    self.track,
                    self.latest_ego,
                    recovery_offset,
                    recovery_config,
                    speed_scale=self.boundary_recovery_throttle_scale,
                )
                throttle = min(max(recovery_throttle, self.config.min_throttle), self.config.target_throttle)
                if wall.margin < 0.0:
                    throttle = self.config.min_throttle
                steering = recovery_steering
                wall_guard_text = " boundary_reject=hard"
            soft_guard_enabled = boundary_guard_enabled and (
                decision.active or not self.boundary_soft_guard_active_only
            )
            if soft_guard_enabled and wall.margin < self.config.wall_soft_margin and not wall_guard_text:
                recovery_config = replace(
                    self.config,
                    lookahead_distance=max(0.25, self.boundary_recovery_lookahead),
                    steering_gain=max(0.1, self.boundary_recovery_steering_gain),
                )
                _, recovery_steering = pure_pursuit_command(
                    self.track,
                    self.latest_ego,
                    recovery_offset,
                    recovery_config,
                    speed_scale=self.boundary_recovery_throttle_scale,
                )
                scale = max(
                    0.0,
                    (wall.margin - self.wall_hard_margin)
                    / max(self.config.wall_soft_margin - self.wall_hard_margin, 1e-3),
                )
                throttle = min(throttle, self.config.target_throttle * scale)
                steering = recovery_steering
                wall_guard_text = " boundary_reject=soft"
        physical_hazard_distance = self.config.opponent_collision_distance + self.opponent_hard_stop_extra_distance
        close_physical_contact = opponent_distance <= physical_hazard_distance
        raw_ego_is_ahead = decision.forward_gap > 0.5 * self.track.total_length
        opponent_wrap_close_behind = (
            not decision.active
            and raw_ego_is_ahead
            and opponent_distance <= self.wrap_behind_escape_distance
            and not close_physical_contact
        )
        ego_is_ahead = raw_ego_is_ahead
        progress_overlap_contact = (
            not ego_is_ahead
            and decision.forward_gap <= max(self.config.trigger_min_gap, self.config.pass_abort_gap)
            and opponent_lateral_sep <= max(
                self.config.lateral_offset_tolerance,
                self.config.opponent_collision_distance + 0.05,
            )
        )
        lateral_setup_needed = (
            decision.active
            and decision.phase in ("PREPARE_PASS", "PASSING")
            and opponent_distance <= self.lateral_setup_distance
            and opponent_lateral_sep < self.lateral_setup_min_sep
            and not wall_guard_text
        )
        if lateral_setup_needed:
            setup_config = replace(
                self.config,
                lookahead_distance=max(0.25, self.lateral_setup_lookahead),
                steering_gain=max(0.1, self.lateral_setup_steering_gain),
            )
            _, setup_steering = pure_pursuit_command(
                self.track,
                self.latest_ego,
                decision.side * self.config.lane_offset,
                setup_config,
                speed_scale=0.5,
            )
            throttle = min(
                throttle,
                max(self.config.min_throttle, min(self.lateral_setup_throttle_cap, self.config.max_throttle)),
            )
            steering = setup_steering
            lateral_setup_text = " lateral_setup=1"
        prepare_close_needed = (
            decision.active
            and decision.phase == "PREPARE_PASS"
            and opponent_distance <= self.prepare_close_distance
            and opponent_lateral_sep < self.prepare_close_lateral_sep
            and not wall_guard_text
        )
        if prepare_close_needed:
            throttle = min(
                throttle,
                max(self.config.min_throttle, min(self.prepare_close_throttle_cap, self.config.max_throttle)),
            )
            prepare_close_text = " prepare_close=1"
        prepare_abort_hold_needed = (
            decision.active
            and decision.phase == "PREPARE_PASS"
            and decision.reason.startswith("prepare_abort_hold_close_")
            and not wall_guard_text
        )
        if prepare_abort_hold_needed:
            hold_config = replace(
                self.config,
                lookahead_distance=max(0.25, self.opponent_guard_lookahead),
                steering_gain=max(0.1, self.opponent_guard_steering_gain),
            )
            _, hold_steering = pure_pursuit_command(
                self.track,
                self.latest_ego,
                decision.side * self.config.lane_offset,
                hold_config,
                speed_scale=0.5,
            )
            throttle = min(throttle, self.config.min_throttle)
            steering = hold_steering
            prepare_abort_hold_text = " prepare_abort_hold=1"
        passing_boost_ready = (
            decision.phase == "PASSING"
            and opponent_lateral_sep >= self.active_release_lateral_offset
            and opponent_distance >= self.passing_boost_min_distance
            and not wall_guard_text
        )
        if passing_boost_ready:
            throttle = max(throttle, self.passing_safe_min_throttle)
            throttle = min(throttle, self.config.max_throttle)
            passing_boost_text = " passing_boost=1"
        active_keepout_distance = self.active_keepout_distance
        active_keepout_lateral_sep = self.active_keepout_lateral_sep
        if self.planner_type == "mpcc":
            active_keepout_distance = max(active_keepout_distance, self.mpcc_active_keepout_distance)
            active_keepout_lateral_sep = max(active_keepout_lateral_sep, self.mpcc_active_keepout_lateral_sep)
        active_keepout_needed = (
            decision.active
            and decision.phase in ("PASSING", "RETURN")
            and opponent_distance <= active_keepout_distance
            and (
                opponent_lateral_sep <= active_keepout_lateral_sep
                or opponent_distance <= physical_hazard_distance
            )
            and (not ego_is_ahead or decision.progress_ahead < self.config.pass_clearance_s)
            and not wall_guard_text
        )
        if active_keepout_needed:
            keepout_offset = decision.side * self.config.lane_offset
            keepout_config = replace(
                self.config,
                lookahead_distance=max(0.25, self.opponent_guard_lookahead),
                steering_gain=max(0.1, self.opponent_guard_steering_gain),
            )
            _, keepout_steering = pure_pursuit_command(
                self.track,
                self.latest_ego,
                keepout_offset,
                keepout_config,
                speed_scale=0.5,
            )
            throttle = min(
                throttle,
                max(self.config.min_throttle, min(self.active_keepout_throttle_cap, self.config.max_throttle)),
            )
            steering = keepout_steering
            active_keepout_text = " active_keepout=1"
        pass_close_hold_needed = (
            (
                (
                    self.planner_type == "mppi"
                    and self.mppi_pass_close_hold_enabled
                    and decision.forward_gap <= self.mppi_pass_close_hold_gap
                    and opponent_distance <= self.mppi_pass_close_hold_distance
                    and opponent_lateral_sep <= self.mppi_pass_close_hold_lateral_sep
                )
                or (
                    self.planner_type == "mpcc"
                    and self.mpcc_pass_close_hold_enabled
                    and decision.forward_gap <= self.mpcc_pass_close_hold_gap
                    and opponent_distance <= self.mpcc_pass_close_hold_distance
                    and opponent_lateral_sep <= self.mpcc_pass_close_hold_lateral_sep
                )
            )
            and decision.active
            and decision.phase == "PASSING"
            and not raw_ego_is_ahead
            and not wall_guard_text
        )
        if pass_close_hold_needed:
            pass_close_throttle_cap = (
                self.mppi_pass_close_hold_throttle_cap
                if self.planner_type == "mppi"
                else self.mpcc_pass_close_hold_throttle_cap
            )
            hold_config = replace(
                self.config,
                lookahead_distance=max(0.25, self.active_close_lookahead),
                steering_gain=max(0.1, self.active_close_steering_gain),
            )
            _, hold_steering = pure_pursuit_command(
                self.track,
                self.latest_ego,
                decision.side * self.config.lane_offset,
                hold_config,
                speed_scale=0.5,
            )
            throttle = min(
                throttle,
                max(self.config.min_throttle, min(pass_close_throttle_cap, self.config.max_throttle)),
            )
            steering = hold_steering
            pass_close_hold_text = " pass_close_hold=1"
        mppi_return_nominal_close_hold_needed = (
            self.planner_type == "mppi"
            and self.mppi_return_nominal_close_hold_enabled
            and decision.active
            and decision.phase == "RETURN"
            and decision.reason == "return_to_nominal"
            and not raw_ego_is_ahead
            and decision.forward_gap <= self.mppi_return_nominal_close_hold_gap
            and opponent_distance <= self.mppi_return_nominal_close_hold_distance
            and opponent_lateral_sep <= self.mppi_return_nominal_close_hold_lateral_sep
            and self.latest_ego.speed >= self.mppi_return_nominal_close_hold_min_speed
            and not wall_guard_text
        )
        if mppi_return_nominal_close_hold_needed:
            hold_config = replace(
                self.config,
                lookahead_distance=max(0.25, self.active_close_lookahead),
                steering_gain=max(0.1, self.active_close_steering_gain),
            )
            _, hold_steering = pure_pursuit_command(
                self.track,
                self.latest_ego,
                decision.side * self.config.lane_offset,
                hold_config,
                speed_scale=0.5,
            )
            throttle = min(
                throttle,
                max(
                    self.config.min_throttle,
                    min(self.mppi_return_nominal_close_hold_throttle_cap, self.config.max_throttle),
                ),
            )
            steering = hold_steering
            mppi_return_nominal_hold_text = " mppi_return_nominal_hold=1"
        return_merge_conflict = (
            decision.active
            and decision.phase == "RETURN"
            and (
                (not ego_is_ahead and decision.forward_gap <= self.return_merge_guard_gap)
                or (ego_is_ahead and decision.progress_ahead <= self.return_merge_guard_gap)
            )
            and opponent_lateral_sep < self.active_release_lateral_offset
        )
        active_close_distance = self.active_close_coast_distance
        active_close_gap = self.active_close_coast_gap
        if self.planner_type == "mppi":
            active_close_distance = max(active_close_distance, self.mppi_active_close_coast_distance)
            active_close_gap = max(active_close_gap, self.mppi_active_close_coast_gap)
        active_close_window = (
            decision.active
            and decision.phase in ("PASSING", "RETURN")
            and (opponent_distance <= active_close_distance or return_merge_conflict or progress_overlap_contact)
            and not wall_guard_text
        )
        active_close_ahead_escape = (
            active_close_window
            and raw_ego_is_ahead
            and decision.progress_ahead < max(self.config.pass_clearance_s, self.return_merge_guard_gap)
        )
        active_close_side_by_side = (
            active_close_window
            and not raw_ego_is_ahead
            and opponent_lateral_sep >= self.active_release_lateral_offset
            and opponent_distance >= max(
                self.active_side_by_side_min_distance,
                self.config.opponent_collision_distance + self.active_side_by_side_extra_distance,
            )
        )
        active_close_coast_needed = (
            active_close_window
            and not raw_ego_is_ahead
            and (decision.forward_gap <= active_close_gap or return_merge_conflict)
            and opponent_lateral_sep < self.active_close_coast_lateral_sep
        )
        if active_close_ahead_escape or active_close_side_by_side or active_close_coast_needed:
            close_config = replace(
                self.config,
                lookahead_distance=max(
                    0.25,
                    self.active_close_lookahead if self.planner_type == "mppi" else self.opponent_guard_lookahead,
                ),
                steering_gain=max(
                    0.1,
                    self.active_close_steering_gain if self.planner_type == "mppi" else self.opponent_guard_steering_gain,
                ),
            )
            _, close_steering = pure_pursuit_command(
                self.track,
                self.latest_ego,
                decision.side * self.config.lane_offset,
                close_config,
                speed_scale=0.5,
            )
            if active_close_ahead_escape:
                throttle = max(
                    throttle,
                    min(max(self.wrap_behind_escape_throttle, self.normal_config.min_throttle), self.normal_config.max_throttle),
                )
                active_close_coast_text = " active_close_escape=1"
            elif active_close_side_by_side:
                throttle = max(
                    throttle,
                    min(max(self.active_side_by_side_crawl_throttle, self.config.min_throttle), self.config.max_throttle),
                )
                active_close_coast_text = " active_close_side_by_side=1"
            else:
                throttle = min(
                    throttle,
                    max(self.config.min_throttle, min(self.active_close_coast_throttle_cap, self.config.max_throttle)),
                )
                active_close_coast_text = " active_close_coast=1"
            steering = close_steering
        trailing_gap = max(self.config.trigger_gap, self.opponent_soft_distance + 0.5)
        close_active_contact = (
            decision.active
            and decision.phase in ("PASSING", "RETURN")
            and not ego_is_ahead
            and opponent_distance <= self.active_opponent_hard_stop_distance
        )
        if (
            opponent_guard_enabled
            and (
                (not ego_is_ahead and decision.forward_gap <= trailing_gap)
                or close_active_contact
                or (return_merge_conflict and not active_close_ahead_escape)
                or close_physical_contact
                or progress_overlap_contact
            )
            and opponent_distance < self.opponent_soft_distance
        ):
            hard_stop_distance = self.opponent_hard_stop_distance
            if decision.active:
                hard_stop_distance = self.active_opponent_hard_stop_distance
                side_by_side_ready = (
                    decision.phase in ("PASSING", "RETURN")
                    and opponent_lateral_sep >= self.active_release_lateral_offset
                )
                if side_by_side_ready:
                    hard_stop_distance = min(hard_stop_distance, self.active_released_hard_stop_distance)
                if return_merge_conflict:
                    hard_stop_distance = max(hard_stop_distance, self.return_merge_guard_distance)
            hard_stop = max(
                hard_stop_distance,
                self.config.opponent_collision_distance + self.opponent_hard_stop_extra_distance,
            )
            if opponent_distance <= hard_stop:
                side_by_side_crawl = (
                    decision.active
                    and decision.phase in ("PASSING", "RETURN")
                    and opponent_lateral_sep >= self.active_release_lateral_offset
                    and opponent_distance >= max(
                        self.active_side_by_side_min_distance,
                        self.config.opponent_collision_distance + self.active_side_by_side_extra_distance,
                    )
                    and not wall_guard_text
                )
                if side_by_side_crawl:
                    throttle = min(
                        max(self.active_side_by_side_crawl_throttle, self.config.min_throttle),
                        self.config.max_throttle,
                    )
                    opponent_guard_text = " opponent_guard=side_by_side_crawl"
                else:
                    guard_offset = 0.0
                    if (
                        decision.active
                        and decision.phase in ("PASSING", "RETURN")
                        and (not ego_is_ahead or close_active_contact or close_physical_contact)
                    ):
                        guard_offset = decision.side * self.config.lane_offset
                    guard_config = self.normal_config
                    if abs(guard_offset) > 1e-6:
                        guard_config = replace(
                            self.normal_config,
                            lookahead_distance=max(0.25, self.opponent_guard_lookahead),
                            steering_gain=max(0.1, self.opponent_guard_steering_gain),
                        )
                    _, recovery_steering = pure_pursuit_command(
                        self.track,
                        self.latest_ego,
                        guard_offset,
                        guard_config,
                        speed_scale=0.5,
                    )
                    brake_ratio = 1.0 - opponent_distance / max(hard_stop, 1e-3)
                    brake_ratio = max(self.opponent_brake_min_ratio, min(1.0, brake_ratio))
                    brake_throttle = self.opponent_brake_throttle * brake_ratio
                    if self.latest_ego.speed <= self.brake_release_speed:
                        brake_throttle = 0.0
                    throttle = min(throttle, brake_throttle)
                    steering = recovery_steering
                    brake_text = " brake_guard=1" if throttle < 0.0 else ""
                    opponent_guard_text = " opponent_guard=trailing_stop"
            elif decision.phase == "TRAILING":
                _, recovery_steering = waypoint_pure_pursuit_command(
                    self.track, self.latest_ego, self.normal_config, speed_scale=0.5
                )
                gap_span = max(self.opponent_soft_distance - hard_stop, 1e-3)
                gap_ratio = (opponent_distance - hard_stop) / gap_span
                gap_ratio = max(0.0, min(1.0, gap_ratio))
                closing_scale = 1.0 / (1.0 + max(0.0, decision.closing_speed) * 1.5)
                follow_cap = max(0.0, self.trailing_follow_throttle) * gap_ratio * closing_scale
                throttle = min(throttle, follow_cap)
                steering = recovery_steering
                opponent_guard_text = " opponent_guard=trailing_follow"
            elif not decision.active:
                _, recovery_steering = waypoint_pure_pursuit_command(
                    self.track, self.latest_ego, self.normal_config, speed_scale=0.5
                )
                throttle = min(throttle, max(0.0, self.opponent_brake_throttle))
                steering = recovery_steering
                opponent_guard_text = " opponent_guard=trailing_slow"
        return_overlap_crawl_needed = (
            decision.active
            and decision.phase == "RETURN"
            and decision.reason == "return_hold_close_overlap"
            and not wall_guard_text
        )
        if return_overlap_crawl_needed:
            return_overlap_crawl_throttle = self.return_overlap_crawl_throttle
            if self.planner_type == "mpcc":
                return_overlap_crawl_throttle = self.mpcc_return_overlap_crawl_throttle
            elif (
                self.mppi_return_brake_guard_crawl_suppress_enabled
                and brake_text
                and opponent_distance <= self.mppi_return_brake_guard_crawl_suppress_distance
            ):
                return_overlap_crawl_throttle = self.config.min_throttle
                mppi_return_crawl_suppress_text = " mppi_return_crawl_suppress=1"
            throttle = max(
                throttle,
                min(max(return_overlap_crawl_throttle, self.config.min_throttle), self.config.max_throttle),
            )
            return_overlap_crawl_text = " return_overlap_crawl=1"
        if (
            opponent_wrap_close_behind
            and not decision.active
            and opponent_distance <= self.wrap_behind_escape_distance
            and not wall_guard_text
        ):
            throttle = max(
                throttle,
                min(max(self.wrap_behind_escape_throttle, self.normal_config.min_throttle), self.normal_config.max_throttle),
            )
            wrap_behind_escape_text = " wrap_behind_escape=1"
        if throttle < 0.0 and not self.allow_reverse:
            throttle = 0.0
            reverse_clamp_text = " reverse_clamp=1"
        if not rclpy.ok():
            return
        self.publish_command(throttle, steering)
        latency = Float32()
        latency.data = float(latency_ms)
        try:
            self.latency_pub.publish(latency)
        except Exception:
            if rclpy.ok():
                raise
            return
        status = String()
        wall_text = ""
        if wall is not None:
            wall_text = (
                f" wall_margin={wall.margin:.2f}"
                f" left_margin={wall.left_margin:.2f}"
                f" right_margin={wall.right_margin:.2f}"
            )
        status.data = (
            f"planner={mode} phase={decision.phase} active={int(decision.active)} side={decision.side} "
            f"gap={decision.forward_gap:.2f} closing={decision.closing_speed:.2f} "
            f"ahead_gap={decision.progress_ahead:.2f} target_offset={decision.target_lateral_offset:.2f} "
            f"success={int(decision.overtake_success)} wall_collision={int(decision.wall_collision)} "
            f"opponent_collision={int(decision.opponent_collision)} overtake_count={decision.success_count} "
            f"latency_ms={latency_ms:.1f} fallback={fallback}"
            f" throttle={throttle:.2f} steering={steering:.2f}{active_floor_text}{normal_start_floor_text}{passing_boost_text}{lateral_setup_text}{prepare_close_text}{prepare_abort_hold_text}{active_keepout_text}{pass_close_hold_text}{mppi_return_nominal_hold_text}{active_close_coast_text}{return_overlap_crawl_text}{mppi_return_crawl_suppress_text}{wrap_behind_escape_text}{brake_text}{reverse_clamp_text}"
            f"{wall_text}{wall_guard_text} opponent_distance={opponent_distance:.2f}"
            f" opponent_lateral_sep={opponent_lateral_sep:.2f}"
            f"{opponent_guard_text} reason={decision.reason}"
        )
        try:
            self.status_pub.publish(status)
        except Exception:
            if rclpy.ok():
                raise
            return
        if self.visualize_rollouts and rclpy.ok():
            self.publish_rollout_markers(debug_result)

    def publish_command(self, throttle: float, steering: float):
        if not rclpy.ok():
            return
        t = Float32()
        s = Float32()
        t.data = float(throttle)
        s.data = float(steering)
        try:
            self.throttle_pub.publish(t)
            self.steering_pub.publish(s)
        except Exception:
            if rclpy.ok():
                raise

    def stop(self):
        self.enabled = False
        try:
            self.publish_command(0.0, 0.0)
        except Exception:
            pass

    def publish_rollout_markers(self, result):
        markers = MarkerArray()
        clear = Marker()
        clear.header.stamp = self.get_clock().now().to_msg()
        clear.header.frame_id = self.frame_id
        clear.ns = "mppi_rollouts"
        clear.id = 0
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        if result is None or not result.debug_rollouts:
            self.rollout_pub.publish(markers)
            return

        costs = [item[0] for item in result.debug_rollouts]
        min_cost = min(costs)
        max_cost = max(costs)
        cost_span = max(max_cost - min_cost, 1e-6)
        now = self.get_clock().now().to_msg()

        for idx, (cost, xs, ys) in enumerate(result.debug_rollouts):
            marker = Marker()
            marker.header.stamp = now
            marker.header.frame_id = self.frame_id
            marker.ns = "mppi_rollouts"
            marker.id = idx + 1
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.018
            rank = (cost - min_cost) / cost_span
            marker.color.a = 0.18 + 0.35 * (1.0 - rank)
            marker.color.r = 1.0
            marker.color.g = 0.2 + 0.65 * (1.0 - rank)
            marker.color.b = 0.05
            for x, y in zip(xs, ys):
                marker.points.append(Point(x=float(x), y=float(y), z=0.08))
            markers.markers.append(marker)

        if result.best_rollout is not None:
            xs, ys = result.best_rollout
            marker = Marker()
            marker.header.stamp = now
            marker.header.frame_id = self.frame_id
            marker.ns = "mppi_best_rollout"
            marker.id = 1000
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.055
            marker.color.a = 1.0
            marker.color.r = 0.05
            marker.color.g = 1.0
            marker.color.b = 0.15
            for x, y in zip(xs, ys):
                marker.points.append(Point(x=float(x), y=float(y), z=0.12))
            markers.markers.append(marker)

        self.rollout_pub.publish(markers)

    def make_line_marker(self, marker_id: int, ns: str, points, z: float, width: float, color):
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = self.frame_id
        marker.ns = ns
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = width
        marker.color.r = float(color[0])
        marker.color.g = float(color[1])
        marker.color.b = float(color[2])
        marker.color.a = float(color[3])
        for x, y in points:
            marker.points.append(Point(x=float(x), y=float(y), z=z))
        return marker

    def publish_wall_markers(self):
        markers = MarkerArray()
        clear = Marker()
        clear.header.stamp = self.get_clock().now().to_msg()
        clear.header.frame_id = self.frame_id
        clear.ns = "wall_boundaries"
        clear.id = 0
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        marker_id = 1
        for ns, points, color in (
            ("inner_wall_csv", self.inner_wall_points, (1.0, 0.85, 0.05, 0.95)),
            ("outer_wall_csv", self.outer_wall_points, (0.05, 0.65, 1.0, 0.95)),
        ):
            if len(points) >= 2:
                closed_points = list(points) + [points[0]]
                markers.markers.append(self.make_line_marker(marker_id, ns, closed_points, 0.04, 0.04, color))
                marker_id += 1

        if self.track.has_boundaries:
            ss = self.track.boundary_profile.s
            left_collision = []
            right_collision = []
            left_soft = []
            right_soft = []
            for s in ss:
                left_limit = self.track.usable_side_offset(float(s), 1, self.config)
                right_limit = self.track.usable_side_offset(float(s), -1, self.config)
                left_soft_limit = max(0.0, left_limit - self.config.wall_soft_margin)
                right_soft_limit = max(0.0, right_limit - self.config.wall_soft_margin)
                left = self.track.sample(float(s), offset=left_limit)
                right = self.track.sample(float(s), offset=-right_limit)
                left_collision.append((left.x, left.y))
                right_collision.append((right.x, right.y))
                left = self.track.sample(float(s), offset=left_soft_limit)
                right = self.track.sample(float(s), offset=-right_soft_limit)
                left_soft.append((left.x, left.y))
                right_soft.append((right.x, right.y))
            markers.markers.append(self.make_line_marker(marker_id, "wall_collision_boundary_left", left_collision, 0.08, 0.03, (1.0, 0.0, 0.0, 0.9)))
            marker_id += 1
            markers.markers.append(self.make_line_marker(marker_id, "wall_collision_boundary_right", right_collision, 0.08, 0.03, (1.0, 0.0, 0.0, 0.9)))
            marker_id += 1
            markers.markers.append(self.make_line_marker(marker_id, "wall_soft_boundary_left", left_soft, 0.07, 0.02, (1.0, 0.55, 0.0, 0.75)))
            marker_id += 1
            markers.markers.append(self.make_line_marker(marker_id, "wall_soft_boundary_right", right_soft, 0.07, 0.02, (1.0, 0.55, 0.0, 0.75)))

        self.wall_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = OvertakingController()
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
