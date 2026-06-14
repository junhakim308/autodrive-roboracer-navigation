#!/usr/bin/env python3

import csv
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .waypoint_io import DEFAULT_PACKAGE_DIR, Waypoints, clamp, normalize_angle


DEFAULT_INNER_WALL = DEFAULT_PACKAGE_DIR / "maps" / "practice_inner_wall.csv"
DEFAULT_OUTER_WALL = DEFAULT_PACKAGE_DIR / "maps" / "practice_outer_wall.csv"


@dataclass
class TrackPose:
    x: float
    y: float
    yaw: float
    kappa: float
    s: float


@dataclass
class VehicleState:
    x: float
    y: float
    yaw: float
    speed: float
    progress: float
    stamp: float


@dataclass
class OpponentPrediction:
    times: np.ndarray
    x: np.ndarray
    y: np.ndarray
    yaw: np.ndarray
    s: np.ndarray


@dataclass
class OvertakeDecision:
    active: bool
    side: int
    desired_offset: float
    forward_gap: float
    closing_speed: float
    reason: str
    phase: str = "FOLLOW"
    overtake_success: bool = False
    target_lateral_offset: float = 0.0
    progress_ahead: float = 0.0
    wall_collision: bool = False
    opponent_collision: bool = False
    success_count: int = 0


@dataclass
class PlannerConfig:
    horizon_steps: int = 16
    dt: float = 0.1
    wheelbase: float = 0.33
    target_throttle: float = 0.04
    min_throttle: float = 0.0
    max_throttle: float = 0.08
    max_steering: float = 1.0
    steering_angle_at_command_one: float = 0.55
    steering_gain: float = 1.0
    curvature_slowdown_gain: float = 2.0
    lane_offset: float = 0.30
    pass_clearance: float = 0.16
    trigger_gap: float = 4.0
    trigger_min_gap: float = 0.18
    pass_abort_gap: float = 0.24
    side_switch_min_clearance_gain: float = 0.25
    closing_speed_margin: float = 0.01
    pass_clearance_s: float = 0.22
    trailing_prepare_time: float = 1.0
    prepare_ramp_time: float = 0.5
    prepare_hold_time: float = 0.6
    prepare_abort_hold_enabled: bool = False
    prepare_abort_hold_distance: float = 0.65
    prepare_abort_hold_lateral_sep: float = 0.45
    passing_timeout: float = 6.0
    return_ramp_time: float = 1.0
    return_merge_guard_gap: float = 0.55
    return_gap_timeout: float = 2.5
    success_hold_time: float = 0.8
    success_cooldown_time: float = 1.5
    lateral_offset_tolerance: float = 0.06
    opponent_collision_distance: float = 0.14
    lookahead_distance: float = 1.2
    vehicle_half_width: float = 0.14
    wall_safety_margin: float = 0.005
    wall_soft_margin: float = 0.08
    wall_soft_weight: float = 20.0
    wall_collision_cost: float = 20000.0
    overtake_wall_margin: float = 0.0
    overtake_feasibility_extra_distance: float = 0.0
    overtake_feasibility_step: float = 0.25
    mpcc_contour_weight: float = 5.0
    mpcc_lag_weight: float = 0.8
    mpcc_speed_weight: float = 0.4
    mpcc_progress_weight: float = 0.7
    mpcc_control_weight: float = 0.08
    mpcc_control_rate_weight: float = 0.18
    mpcc_obstacle_slack_weight: float = 80.0
    opponent_planning_clearance_margin: float = 0.005
    mppi_progress_weight: float = 0.45
    mppi_pass_ahead_weight: float = 0.35


@dataclass
class WallMargin:
    cost: float
    margin: float
    half_width: float
    lateral_error: float
    s: float
    left_margin: float = float("inf")
    right_margin: float = float("inf")


@dataclass
class BoundaryProfile:
    s: np.ndarray
    left_clearance: np.ndarray
    right_clearance: np.ndarray


class TrackModel:
    def __init__(self, waypoints: Waypoints, boundary_profile: Optional[BoundaryProfile] = None):
        self.waypoints = waypoints
        closing = math.hypot(waypoints.x[0] - waypoints.x[-1], waypoints.y[0] - waypoints.y[-1])
        self.total_length = float(waypoints.s[-1] + closing)
        self._s_ext = np.r_[waypoints.s, self.total_length]
        self._x_ext = np.r_[waypoints.x, waypoints.x[0]]
        self._y_ext = np.r_[waypoints.y, waypoints.y[0]]
        self._yaw_ext = np.r_[np.unwrap(waypoints.yaw), np.unwrap(waypoints.yaw)[0]]
        self._kappa_ext = np.r_[waypoints.kappa, waypoints.kappa[0]]
        self.boundary_profile = self._prepare_boundary_profile(boundary_profile)

    def _prepare_boundary_profile(self, profile: Optional[BoundaryProfile]) -> Optional[BoundaryProfile]:
        if profile is None:
            return None
        s = np.asarray(profile.s, dtype=float)
        left_clearance = np.asarray(profile.left_clearance, dtype=float)
        right_clearance = np.asarray(profile.right_clearance, dtype=float)
        valid = (
            np.isfinite(s)
            & np.isfinite(left_clearance)
            & np.isfinite(right_clearance)
            & (left_clearance > 0.0)
            & (right_clearance > 0.0)
        )
        s = s[valid]
        left_clearance = left_clearance[valid]
        right_clearance = right_clearance[valid]
        if len(s) < 2:
            raise ValueError("Boundary profile must contain at least two valid samples")
        s = np.mod(s, self.total_length)
        order = np.argsort(s)
        s = s[order]
        left_clearance = left_clearance[order]
        right_clearance = right_clearance[order]
        unique_s, unique_idx = np.unique(s, return_index=True)
        return BoundaryProfile(
            s=unique_s,
            left_clearance=left_clearance[unique_idx],
            right_clearance=right_clearance[unique_idx],
        )

    def wrap_s(self, s: float) -> float:
        if self.total_length <= 0.0:
            return 0.0
        return float(s % self.total_length)

    def forward_delta(self, start_s: float, end_s: float) -> float:
        return self.wrap_s(end_s - start_s)

    def signed_progress_jump(self, old_s: float, new_s: float) -> float:
        delta = self.forward_delta(old_s, new_s)
        if delta > 0.5 * self.total_length:
            delta -= self.total_length
        return float(delta)

    def sample(self, s: float, offset: float = 0.0) -> TrackPose:
        s_wrapped = self.wrap_s(s)
        x = float(np.interp(s_wrapped, self._s_ext, self._x_ext))
        y = float(np.interp(s_wrapped, self._s_ext, self._y_ext))
        yaw = float(normalize_angle(np.interp(s_wrapped, self._s_ext, self._yaw_ext)))
        kappa = float(np.interp(s_wrapped, self._s_ext, self._kappa_ext))
        if abs(offset) > 1e-9:
            x += -math.sin(yaw) * offset
            y += math.cos(yaw) * offset
        return TrackPose(x=x, y=y, yaw=yaw, kappa=kappa, s=s_wrapped)

    def project(self, x: float, y: float) -> TrackPose:
        dx = self.waypoints.x - x
        dy = self.waypoints.y - y
        idx = int(np.argmin(dx * dx + dy * dy))
        return TrackPose(
            x=float(self.waypoints.x[idx]),
            y=float(self.waypoints.y[idx]),
            yaw=float(self.waypoints.yaw[idx]),
            kappa=float(self.waypoints.kappa[idx]),
            s=float(self.waypoints.s[idx]),
        )

    def lateral_error(self, x: float, y: float, s: float) -> float:
        pose = self.sample(s)
        dx = x - pose.x
        dy = y - pose.y
        return float(-math.sin(pose.yaw) * dx + math.cos(pose.yaw) * dy)

    @property
    def has_boundaries(self) -> bool:
        return self.boundary_profile is not None

    def half_width(self, s: float) -> float:
        return min(self.side_clearance(s, 1), self.side_clearance(s, -1))

    def side_clearance(self, s: float, side: int) -> float:
        if self.boundary_profile is None:
            return float("inf")
        if side not in (-1, 1):
            raise ValueError("side must be -1 or 1")
        s_wrapped = self.wrap_s(s)
        bp = self.boundary_profile
        s_ext = np.r_[bp.s, self.total_length]
        clearances = bp.left_clearance if side > 0 else bp.right_clearance
        clearance_ext = np.r_[clearances, clearances[0]]
        return float(np.interp(s_wrapped, s_ext, clearance_ext))

    def usable_side_offset(self, s: float, side: int, config: PlannerConfig, extra_margin: float = 0.0) -> float:
        return max(
            0.0,
            self.side_clearance(s, side)
            - config.vehicle_half_width
            - config.wall_safety_margin
            - extra_margin,
        )

    def wall_margin(self, x: float, y: float, config: PlannerConfig) -> WallMargin:
        center = self.project(x, y)
        lateral = self.lateral_error(x, y, center.s)
        left_clearance = self.side_clearance(center.s, 1)
        right_clearance = self.side_clearance(center.s, -1)
        left_margin = left_clearance - config.vehicle_half_width - config.wall_safety_margin - lateral
        right_margin = right_clearance - config.vehicle_half_width - config.wall_safety_margin + lateral
        margin = min(left_margin, right_margin)
        return WallMargin(
            cost=0.0,
            margin=float(margin),
            half_width=float(min(left_clearance, right_clearance)),
            lateral_error=float(lateral),
            s=float(center.s),
            left_margin=float(left_margin),
            right_margin=float(right_margin),
        )


def _read_wall_clearance_csv(path: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    ss, clearances, xs, ys = [], [], [], []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        required = {"x_m", "y_m", "s_ref_m", "clearance_from_centerline_m"}
        missing = required.difference(reader.fieldnames or [])
        if missing:
            raise ValueError(f"{path} missing columns: {sorted(missing)}")
        for row in reader:
            xs.append(float(row["x_m"]))
            ys.append(float(row["y_m"]))
            ss.append(float(row["s_ref_m"]))
            clearances.append(float(row["clearance_from_centerline_m"]))
    if len(ss) < 2:
        raise ValueError(f"{path} must contain at least two wall samples")
    return (
        np.asarray(ss, dtype=float),
        np.asarray(clearances, dtype=float),
        np.asarray(xs, dtype=float),
        np.asarray(ys, dtype=float),
    )


def _centerline_lateral_from_waypoints(waypoints: Waypoints, x: float, y: float, s: float) -> float:
    closing = math.hypot(waypoints.x[0] - waypoints.x[-1], waypoints.y[0] - waypoints.y[-1])
    total_length = float(waypoints.s[-1] + closing)
    s_wrapped = float(s % total_length) if total_length > 0.0 else float(s)
    s_ext = np.r_[waypoints.s, total_length]
    x_ext = np.r_[waypoints.x, waypoints.x[0]]
    y_ext = np.r_[waypoints.y, waypoints.y[0]]
    yaw_ext = np.r_[np.unwrap(waypoints.yaw), np.unwrap(waypoints.yaw)[0]]
    cx = float(np.interp(s_wrapped, s_ext, x_ext))
    cy = float(np.interp(s_wrapped, s_ext, y_ext))
    yaw = float(normalize_angle(np.interp(s_wrapped, s_ext, yaw_ext)))
    return float(-math.sin(yaw) * (x - cx) + math.cos(yaw) * (y - cy))


def _side_profile_from_wall_samples(
    waypoints: Waypoints,
    samples: Sequence[Tuple[float, float, float, float]],
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    left_s, left_clearance, right_s, right_clearance = [], [], [], []
    for s, clearance, x, y in samples:
        lateral = _centerline_lateral_from_waypoints(waypoints, x, y, s)
        if lateral >= 0.0:
            left_s.append(s)
            left_clearance.append(abs(clearance))
        else:
            right_s.append(s)
            right_clearance.append(abs(clearance))
    if len(left_s) < 2 or len(right_s) < 2:
        raise ValueError("Wall CSVs must provide at least two projected samples on each side of the centerline")
    return (
        np.asarray(left_s, dtype=float),
        np.asarray(left_clearance, dtype=float),
        np.asarray(right_s, dtype=float),
        np.asarray(right_clearance, dtype=float),
    )


def load_boundary_profile(inner_wall_csv: str, outer_wall_csv: str, waypoints: Waypoints) -> BoundaryProfile:
    inner_s, inner_clearance, inner_x, inner_y = _read_wall_clearance_csv(inner_wall_csv)
    outer_s, outer_clearance, outer_x, outer_y = _read_wall_clearance_csv(outer_wall_csv)
    samples = list(zip(inner_s, inner_clearance, inner_x, inner_y))
    samples.extend(zip(outer_s, outer_clearance, outer_x, outer_y))
    left_s, left_clearance, right_s, right_clearance = _side_profile_from_wall_samples(waypoints, samples)
    s_grid = np.unique(np.r_[left_s, right_s])
    left_order = np.argsort(left_s)
    right_order = np.argsort(right_s)
    left_interp = np.interp(s_grid, left_s[left_order], left_clearance[left_order])
    right_interp = np.interp(s_grid, right_s[right_order], right_clearance[right_order])
    return BoundaryProfile(s=s_grid, left_clearance=left_interp, right_clearance=right_interp)


def load_boundary_profile_if_available(inner_wall_csv: str, outer_wall_csv: str, waypoints: Waypoints) -> Optional[BoundaryProfile]:
    if not inner_wall_csv or not outer_wall_csv:
        return None
    if not Path(inner_wall_csv).is_file() or not Path(outer_wall_csv).is_file():
        return None
    return load_boundary_profile(inner_wall_csv, outer_wall_csv, waypoints)


class ProgressEstimator:
    def __init__(self, track: TrackModel):
        self.track = track
        self.last_s: Optional[float] = None
        self.last_t: Optional[float] = None
        self.last_speed = 0.0

    def update(self, x: float, y: float, yaw: float, stamp: Optional[float] = None, measured_speed: float = 0.0) -> VehicleState:
        now = time.time() if stamp is None else float(stamp)
        projected = self.track.project(x, y)
        speed = abs(float(measured_speed))
        if self.last_s is not None and self.last_t is not None:
            dt = max(now - self.last_t, 1e-3)
            ds = self.track.signed_progress_jump(self.last_s, projected.s)
            derived = max(ds / dt, 0.0)
            if speed <= 1e-3:
                speed = derived
            else:
                speed = 0.5 * speed + 0.5 * derived
        self.last_s = projected.s
        self.last_t = now
        self.last_speed = speed
        return VehicleState(x=x, y=y, yaw=yaw, speed=speed, progress=projected.s, stamp=now)


def predict_opponent(track: TrackModel, state: VehicleState, speed: float, horizon_steps: int, dt: float) -> OpponentPrediction:
    times = np.arange(horizon_steps + 1, dtype=float) * dt
    ss = np.asarray([track.wrap_s(state.progress + speed * t) for t in times], dtype=float)
    poses = [track.sample(float(s)) for s in ss]
    return OpponentPrediction(
        times=times,
        x=np.asarray([p.x for p in poses], dtype=float),
        y=np.asarray([p.y for p in poses], dtype=float),
        yaw=np.asarray([p.yaw for p in poses], dtype=float),
        s=ss,
    )


def choose_overtake_side(track: TrackModel, ego: VehicleState, opponent: VehicleState, lane_offset: float) -> int:
    lateral = track.lateral_error(ego.x, ego.y, ego.progress)
    opp_pose = track.sample(opponent.progress)
    curvature_bias = -1 if opp_pose.kappa > 0.0 else 1
    left_score = abs(lane_offset - lateral) + (0.05 if curvature_bias < 0 else 0.0)
    right_score = abs(-lane_offset - lateral) + (0.05 if curvature_bias > 0 else 0.0)
    return 1 if left_score <= right_score else -1


def overtake_side_feasibility(
    track: TrackModel,
    ego: VehicleState,
    opponent: VehicleState,
    config: PlannerConfig,
    side: int,
) -> Tuple[bool, float, float, str]:
    if side not in (-1, 1):
        return False, 0.0, 0.0, "invalid_side"
    if not track.has_boundaries:
        return True, float(side * config.lane_offset), float("inf"), "no_boundary_profile"

    forward_gap = track.forward_delta(ego.progress, opponent.progress)
    check_distance = max(
        config.lookahead_distance,
        forward_gap + config.lookahead_distance + config.overtake_feasibility_extra_distance,
    )
    step = max(config.overtake_feasibility_step, 0.05)
    count = max(2, int(math.ceil(check_distance / step)) + 1)
    min_available_offset = float("inf")
    for i in range(count):
        s = ego.progress + min(i * step, check_distance)
        available_offset = (
            track.usable_side_offset(s, side, config, extra_margin=config.overtake_wall_margin)
        )
        min_available_offset = min(min_available_offset, available_offset)

    required_offset = max(config.pass_clearance, config.lane_offset)
    if min_available_offset < required_offset:
        return (
            False,
            0.0,
            float(min_available_offset),
            f"blocked_by_wall_space need={required_offset:.2f} available={min_available_offset:.2f}",
        )
    return True, float(side * required_offset), float(min_available_offset), "space_available"


def _select_overtake_candidate(
    track: TrackModel,
    ego: VehicleState,
    opponent: VehicleState,
    config: PlannerConfig,
    opponent_speed: float,
    forced_side: int = 0,
    allow_non_closing: bool = False,
) -> Tuple[bool, int, float, float, float, str]:
    forward_gap = track.forward_delta(ego.progress, opponent.progress)
    closing = ego.speed - opponent_speed
    min_pass_gap = max(config.trigger_min_gap, config.pass_abort_gap)
    in_window = min_pass_gap <= forward_gap + 1e-6 and forward_gap <= config.trigger_gap + 1e-6
    active = bool(in_window and (closing >= config.closing_speed_margin or allow_non_closing))
    if active:
        preferred = forced_side if forced_side in (-1, 1) else choose_overtake_side(track, ego, opponent, config.lane_offset)
        candidates = [preferred] if forced_side in (-1, 1) else [preferred, -preferred]
        failed_reasons = []
        feasible_candidates = []
        for side in candidates:
            feasible, desired_offset, available_offset, reason = overtake_side_feasibility(track, ego, opponent, config, side)
            if feasible:
                feasible_candidates.append((available_offset, side, desired_offset, reason))
                continue
            failed_reasons.append(f"side={side}:{reason}")
        if feasible_candidates:
            preferred_candidate = next((item for item in feasible_candidates if item[1] == preferred), None)
            widest_candidate = max(feasible_candidates, key=lambda item: item[0])
            if (
                preferred_candidate is not None
                and widest_candidate[0] - preferred_candidate[0] < config.side_switch_min_clearance_gain
            ):
                available_offset, side, desired_offset, reason = preferred_candidate
            else:
                available_offset, side, desired_offset, reason = widest_candidate
            return (
                True,
                side,
                desired_offset,
                float(forward_gap),
                float(closing),
                f"closing_on_opponent_{reason}_available={available_offset:.2f}",
            )
        return False, 0, 0.0, float(forward_gap), float(closing), "overtake_infeasible_" + ";".join(failed_reasons)
    if in_window and allow_non_closing:
        return False, 0, 0.0, float(forward_gap), float(closing), "overtake_infeasible_no_space"
    return False, 0, 0.0, float(forward_gap), float(closing), "follow_centerline"


def make_overtake_decision(
    track: TrackModel,
    ego: VehicleState,
    opponent: VehicleState,
    config: PlannerConfig,
    opponent_speed: float,
    forced_side: int = 0,
) -> OvertakeDecision:
    active, side, desired_offset, forward_gap, closing, reason = _select_overtake_candidate(
        track,
        ego,
        opponent,
        config,
        opponent_speed,
        forced_side,
    )
    return OvertakeDecision(
        active=active,
        side=side,
        desired_offset=desired_offset,
        forward_gap=forward_gap,
        closing_speed=closing,
        reason=reason,
        phase="PREPARE_PASS" if active else "FOLLOW",
        target_lateral_offset=desired_offset,
    )


class OvertakeStateMachine:
    FOLLOW = "FOLLOW"
    TRAILING = "TRAILING"
    PREPARE_PASS = "PREPARE_PASS"
    PASSING = "PASSING"
    RETURN = "RETURN"
    SUCCESS_COOLDOWN = "SUCCESS_COOLDOWN"

    def __init__(self):
        self.phase = self.FOLLOW
        self.side = 0
        self.phase_start_time = 0.0
        self.success_since: Optional[float] = None
        self.pass_had_collision = False
        self.last_success_time = -float("inf")
        self.success_count = 0

    def reset(self):
        self.phase = self.FOLLOW
        self.side = 0
        self.phase_start_time = 0.0
        self.success_since = None
        self.pass_had_collision = False
        self.last_success_time = -float("inf")
        self.success_count = 0

    def _transition(self, phase: str, now: float, side: Optional[int] = None):
        self.phase = phase
        self.phase_start_time = now
        self.success_since = None
        if side is not None:
            self.side = side
        if phase in (self.FOLLOW, self.TRAILING):
            self.side = 0
            self.pass_had_collision = False
        elif phase == self.PREPARE_PASS:
            self.pass_had_collision = False

    def _collision_flags(
        self,
        track: TrackModel,
        ego: VehicleState,
        opponent: VehicleState,
        config: PlannerConfig,
    ) -> Tuple[bool, bool]:
        wall_collision = False
        if track.has_boundaries:
            wall_collision = track.wall_margin(ego.x, ego.y, config).margin < 0.0
        opponent_collision = distance_xy((ego.x, ego.y), (opponent.x, opponent.y)) <= config.opponent_collision_distance
        return wall_collision, opponent_collision

    def update(
        self,
        track: TrackModel,
        ego: VehicleState,
        opponent: VehicleState,
        config: PlannerConfig,
        opponent_speed: float,
        forced_side: int = 0,
        now: Optional[float] = None,
    ) -> OvertakeDecision:
        now = time.time() if now is None else float(now)
        allow_non_closing = (
            self.phase == self.TRAILING
            and now - self.phase_start_time >= config.trailing_prepare_time
        )
        active, candidate_side, desired_offset, forward_gap, closing, trigger_reason = _select_overtake_candidate(
            track,
            ego,
            opponent,
            config,
            opponent_speed,
            forced_side,
            allow_non_closing=allow_non_closing,
        )
        lateral = track.lateral_error(ego.x, ego.y, ego.progress)
        opponent_lateral = track.lateral_error(opponent.x, opponent.y, opponent.progress)
        opponent_lateral_sep = abs(lateral - opponent_lateral)
        raw_ahead_gap = track.forward_delta(opponent.progress, ego.progress)
        ego_is_ahead = forward_gap > 0.5 * track.total_length
        ahead_gap = raw_ahead_gap if ego_is_ahead else 0.0
        opponent_distance = distance_xy((ego.x, ego.y), (opponent.x, opponent.y))
        wall_collision, opponent_collision = self._collision_flags(track, ego, opponent, config)
        collision_now = wall_collision or opponent_collision
        if collision_now and self.phase in (self.PREPARE_PASS, self.PASSING, self.RETURN):
            self.pass_had_collision = True

        target_offset = 0.0
        reason = trigger_reason
        success = False
        close_below_trigger_gap = (
            forward_gap < config.trigger_min_gap
            and opponent_distance <= max(config.pass_abort_gap, config.opponent_collision_distance + config.vehicle_half_width)
        )
        progress_overlap_below_trigger_gap = (
            forward_gap < config.trigger_min_gap
            and opponent_lateral_sep <= max(config.lateral_offset_tolerance, config.opponent_collision_distance + 0.05)
        )
        should_trail = (
            not ego_is_ahead
            and (
                config.trigger_min_gap <= forward_gap <= config.trigger_gap
                or close_below_trigger_gap
                or progress_overlap_below_trigger_gap
            )
        )

        offset_reached_for_pass = (
            self.phase == self.PREPARE_PASS
            and abs(lateral - self.side * config.lane_offset) <= config.lateral_offset_tolerance
        )
        pass_lane_reached = (
            self.side in (-1, 1)
            and self.phase == self.PASSING
            and self.side * lateral >= config.lane_offset - config.lateral_offset_tolerance
        )
        pass_too_close = (
            self.phase == self.PREPARE_PASS
            and not offset_reached_for_pass
            and not ego_is_ahead
            and forward_gap < config.pass_abort_gap - 1e-6
        )
        pass_gap_below_min = (
            self.phase == self.PREPARE_PASS
            and not ego_is_ahead
            and forward_gap < config.trigger_min_gap - 1e-6
            and not pass_lane_reached
        )
        prepare_abort_hold = (
            config.prepare_abort_hold_enabled
            and self.phase == self.PREPARE_PASS
            and not ego_is_ahead
            and not offset_reached_for_pass
            and (pass_gap_below_min or pass_too_close)
            and opponent_distance <= config.prepare_abort_hold_distance
            and opponent_lateral_sep <= config.prepare_abort_hold_lateral_sep
        )
        if prepare_abort_hold:
            target_offset = self.side * config.lane_offset
            return OvertakeDecision(
                active=True,
                side=self.side,
                desired_offset=target_offset,
                forward_gap=forward_gap,
                closing_speed=closing,
                reason="prepare_abort_hold_close_" + trigger_reason,
                phase=self.phase,
                target_lateral_offset=target_offset,
                progress_ahead=float(ahead_gap),
                wall_collision=wall_collision,
                opponent_collision=opponent_collision,
                success_count=self.success_count,
            )
        if pass_gap_below_min:
            self._transition(self.TRAILING, now)
            return OvertakeDecision(
                active=False,
                side=0,
                desired_offset=0.0,
                forward_gap=forward_gap,
                closing_speed=closing,
                reason="abort_pass_gap_below_min_" + trigger_reason,
                phase=self.phase,
                target_lateral_offset=0.0,
                progress_ahead=float(ahead_gap),
                wall_collision=wall_collision,
                opponent_collision=opponent_collision,
                success_count=self.success_count,
            )
        if pass_too_close:
            self._transition(self.TRAILING, now)
            return OvertakeDecision(
                active=False,
                side=0,
                desired_offset=0.0,
                forward_gap=forward_gap,
                closing_speed=closing,
                reason="abort_pass_too_close_" + trigger_reason,
                phase=self.phase,
                target_lateral_offset=0.0,
                progress_ahead=float(ahead_gap),
                wall_collision=wall_collision,
                opponent_collision=opponent_collision,
                success_count=self.success_count,
            )
        lost_pass_target = (
            self.phase in (self.PREPARE_PASS, self.PASSING)
            and not ego_is_ahead
            and not active
            and forward_gap > config.trigger_gap
        )
        if lost_pass_target:
            self._transition(self.FOLLOW, now)
            return OvertakeDecision(
                active=False,
                side=0,
                desired_offset=0.0,
                forward_gap=forward_gap,
                closing_speed=closing,
                reason="abort_pass_target_lost_" + trigger_reason,
                phase=self.phase,
                target_lateral_offset=0.0,
                progress_ahead=float(ahead_gap),
                wall_collision=wall_collision,
                opponent_collision=opponent_collision,
                success_count=self.success_count,
            )

        if self.phase == self.FOLLOW:
            if now - self.last_success_time < config.success_cooldown_time:
                reason = "success_cooldown"
            elif active:
                self._transition(self.PREPARE_PASS, now, candidate_side)
                reason = "trigger_prepare_pass_" + trigger_reason
            elif should_trail:
                self._transition(self.TRAILING, now)
                return OvertakeDecision(
                    active=False,
                    side=0,
                    desired_offset=0.0,
                    forward_gap=forward_gap,
                    closing_speed=closing,
                    reason="trail_opponent_" + trigger_reason,
                    phase=self.phase,
                    target_lateral_offset=0.0,
                    progress_ahead=float(ahead_gap),
                    wall_collision=wall_collision,
                    opponent_collision=opponent_collision,
                    success_count=self.success_count,
                )
            else:
                return OvertakeDecision(
                    active=False,
                    side=0,
                    desired_offset=0.0,
                    forward_gap=forward_gap,
                    closing_speed=closing,
                    reason=reason,
                    phase=self.phase,
                    target_lateral_offset=0.0,
                    progress_ahead=float(ahead_gap),
                    wall_collision=wall_collision,
                    opponent_collision=opponent_collision,
                    success_count=self.success_count,
                )

        if self.phase == self.TRAILING:
            if active:
                self._transition(self.PREPARE_PASS, now, candidate_side)
                reason = "trigger_prepare_pass_" + trigger_reason
            elif should_trail:
                return OvertakeDecision(
                    active=False,
                    side=0,
                    desired_offset=0.0,
                    forward_gap=forward_gap,
                    closing_speed=closing,
                    reason="trail_opponent_" + trigger_reason,
                    phase=self.phase,
                    target_lateral_offset=0.0,
                    progress_ahead=float(ahead_gap),
                    wall_collision=wall_collision,
                    opponent_collision=opponent_collision,
                    success_count=self.success_count,
                )
            else:
                self._transition(self.FOLLOW, now)
                return OvertakeDecision(
                    active=False,
                    side=0,
                    desired_offset=0.0,
                    forward_gap=forward_gap,
                    closing_speed=closing,
                    reason="trail_complete_" + trigger_reason,
                    phase=self.phase,
                    target_lateral_offset=0.0,
                    progress_ahead=float(ahead_gap),
                    wall_collision=wall_collision,
                    opponent_collision=opponent_collision,
                    success_count=self.success_count,
                )

        if self.phase == self.PREPARE_PASS:
            elapsed = max(0.0, now - self.phase_start_time)
            ramp = min(1.0, elapsed / max(config.prepare_ramp_time, 1e-3))
            target_offset = self.side * config.lane_offset * ramp
            offset_reached = abs(lateral - self.side * config.lane_offset) <= config.lateral_offset_tolerance
            lateral_sep_ready = opponent_lateral_sep >= max(
                config.lateral_offset_tolerance,
                config.lane_offset - config.lateral_offset_tolerance,
            )
            hold_elapsed = elapsed >= config.prepare_ramp_time + config.prepare_hold_time
            reason = "prepare_pass_ramp"
            if lateral_sep_ready and (offset_reached or hold_elapsed):
                self._transition(self.PASSING, now)
                target_offset = self.side * config.lane_offset
                reason = "prepare_pass_complete"
            elif hold_elapsed:
                target_offset = self.side * config.lane_offset
                reason = "prepare_pass_wait_lateral_sep"

        if self.phase == self.PASSING:
            elapsed = max(0.0, now - self.phase_start_time)
            target_offset = self.side * config.lane_offset
            reason = "passing_hold_offset"
            if collision_now:
                self._transition(self.RETURN, now)
                reason = "collision_return"
            elif ahead_gap >= config.pass_clearance_s:
                self._transition(self.RETURN, now)
                reason = "pass_clearance_reached_return"
            elif elapsed >= config.passing_timeout:
                self._transition(self.RETURN, now)
                reason = "pass_timeout_return"

        if self.phase == self.RETURN:
            elapsed = max(0.0, now - self.phase_start_time)
            ramp = min(1.0, elapsed / max(config.return_ramp_time, 1e-3))
            target_offset = self.side * config.lane_offset * (1.0 - ramp)
            clear_ahead = ahead_gap >= config.pass_clearance_s
            merge_clear_ahead = ahead_gap >= max(config.pass_clearance_s, config.pass_abort_gap)
            close_overlap = (
                opponent_distance <= max(config.pass_abort_gap, config.opponent_collision_distance + config.lane_offset)
                and opponent_lateral_sep <= max(config.lateral_offset_tolerance, config.lane_offset - config.lateral_offset_tolerance)
            )
            progress_overlap = (
                not ego_is_ahead
                and forward_gap <= config.return_merge_guard_gap
                and opponent_lateral_sep <= max(config.lateral_offset_tolerance, config.lane_offset - config.lateral_offset_tolerance)
            )
            return_blocked = collision_now or (not merge_clear_ahead and not ego_is_ahead)
            if ego_is_ahead and clear_ahead and not merge_clear_ahead:
                return_blocked = True
            if close_overlap or progress_overlap:
                return_blocked = True
            if return_blocked and elapsed >= config.return_gap_timeout:
                next_phase = self.TRAILING if should_trail else self.FOLLOW
                self._transition(next_phase, now)
                return OvertakeDecision(
                    active=False,
                    side=0,
                    desired_offset=0.0,
                    forward_gap=forward_gap,
                    closing_speed=closing,
                    reason="return_abort_gap_not_held",
                    phase=self.phase,
                    target_lateral_offset=0.0,
                    progress_ahead=float(ahead_gap),
                    wall_collision=wall_collision,
                    opponent_collision=opponent_collision,
                    success_count=self.success_count,
                )
            if return_blocked:
                target_offset = self.side * config.lane_offset
                if close_overlap or progress_overlap:
                    reason = "return_hold_close_overlap"
            target_returned = abs(target_offset) <= config.lateral_offset_tolerance
            ego_returned = abs(lateral) <= max(config.lateral_offset_tolerance, 0.5 * config.lane_offset)
            success_candidate = merge_clear_ahead and target_returned and ego_returned and not self.pass_had_collision and not collision_now
            if success_candidate:
                if self.success_since is None:
                    self.success_since = now
                success = now - self.success_since >= config.success_hold_time
            else:
                self.success_since = None
            if reason not in (
                "collision_return",
                "pass_clearance_reached_return",
                "pass_timeout_return",
                "return_hold_close_overlap",
            ):
                reason = "return_to_nominal"
            if success:
                self.last_success_time = now
                self.success_count += 1
                self._transition(self.SUCCESS_COOLDOWN, now)
                target_offset = 0.0
                reason = "overtake_success"
            elif target_returned and not clear_ahead:
                self._transition(self.FOLLOW, now)
                target_offset = 0.0
                reason = "return_complete_gap_not_held"

        if self.phase == self.SUCCESS_COOLDOWN:
            target_offset = 0.0
            reason = "success_cooldown"
            if now - self.phase_start_time >= config.success_cooldown_time:
                self._transition(self.FOLLOW, now)
                reason = "follow_after_success_cooldown"

        return OvertakeDecision(
            active=self.phase in (self.PREPARE_PASS, self.PASSING, self.RETURN),
            side=self.side,
            desired_offset=float(target_offset),
            forward_gap=forward_gap,
            closing_speed=closing,
            reason=reason,
            phase=self.phase,
            overtake_success=success,
            target_lateral_offset=float(target_offset),
            progress_ahead=float(ahead_gap),
            wall_collision=wall_collision,
            opponent_collision=opponent_collision,
            success_count=self.success_count,
        )


def distance_xy(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    return float(math.hypot(a[0] - b[0], a[1] - b[1]))


def is_collision(distance: float, threshold: float) -> bool:
    return distance <= threshold


def is_near_miss(distance: float, threshold: float) -> bool:
    return distance <= threshold


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    half = 0.5 * yaw
    return 0.0, 0.0, math.sin(half), math.cos(half)


def path_clearance_cost(xs: Sequence[float], ys: Sequence[float], opponent: OpponentPrediction, clearance: float) -> float:
    n = min(len(xs), len(opponent.x))
    cost = 0.0
    for i in range(n):
        dist = math.hypot(float(xs[i]) - float(opponent.x[i]), float(ys[i]) - float(opponent.y[i]))
        cost += max(0.0, clearance - dist) ** 2
    return float(cost)


def corridor_points(track: TrackModel, start_s: float, speed: float, dt: float, steps: int, offset: float) -> List[TrackPose]:
    return [track.sample(start_s + max(speed, 0.2) * dt * i, offset=offset) for i in range(steps + 1)]


def waypoint_lookahead_index(track: TrackModel, nearest: int, lookahead_distance: float) -> int:
    start_s = track.waypoints.s[nearest]
    n = len(track.waypoints.s)
    idx = nearest
    for step in range(n):
        idx = (nearest + step) % n
        if idx >= nearest:
            ds = track.waypoints.s[idx] - start_s
        else:
            ds = track.total_length - start_s + track.waypoints.s[idx]
        if ds >= lookahead_distance:
            return int(idx)
    return int(nearest)


def waypoint_pure_pursuit_command(
    track: TrackModel,
    ego: VehicleState,
    config: PlannerConfig,
    speed_scale: float = 1.0,
) -> Tuple[float, float]:
    dx_all = track.waypoints.x - ego.x
    dy_all = track.waypoints.y - ego.y
    nearest = int(np.argmin(dx_all * dx_all + dy_all * dy_all))
    target_idx = waypoint_lookahead_index(track, nearest, config.lookahead_distance)
    dx = float(track.waypoints.x[target_idx]) - ego.x
    dy = float(track.waypoints.y[target_idx]) - ego.y
    ld = max(math.hypot(dx, dy), 1e-3)
    alpha = normalize_angle(math.atan2(dy, dx) - ego.yaw)
    steering_angle = math.atan2(2.0 * config.wheelbase * math.sin(alpha), ld)
    steering = config.steering_gain * steering_angle / max(config.steering_angle_at_command_one, 1e-3)
    throttle = config.target_throttle * clamp(speed_scale, 0.35, 1.35)
    curvature = abs(float(track.waypoints.kappa[target_idx]))
    throttle /= 1.0 + config.curvature_slowdown_gain * curvature
    return (
        clamp(throttle, config.min_throttle, config.max_throttle),
        clamp(steering, -config.max_steering, config.max_steering),
    )


def pure_pursuit_command(
    track: TrackModel,
    ego: VehicleState,
    offset: float,
    config: PlannerConfig,
    speed_scale: float = 1.0,
) -> Tuple[float, float]:
    target_s = ego.progress + config.lookahead_distance
    target = track.sample(target_s, offset=offset)
    dx = target.x - ego.x
    dy = target.y - ego.y
    ld = max(math.hypot(dx, dy), 1e-3)
    alpha = normalize_angle(math.atan2(dy, dx) - ego.yaw)
    steering_angle = math.atan2(2.0 * config.wheelbase * math.sin(alpha), ld)
    steering = config.steering_gain * steering_angle / max(config.steering_angle_at_command_one, 1e-3)
    throttle = config.target_throttle * clamp(speed_scale, 0.35, 1.35)
    curvature = abs(track.sample(target_s).kappa)
    throttle /= 1.0 + config.curvature_slowdown_gain * curvature
    return (
        clamp(throttle, config.min_throttle, config.max_throttle),
        clamp(steering, -config.max_steering, config.max_steering),
    )
