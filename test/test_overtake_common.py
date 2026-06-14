import math

import numpy as np

from autodrive_roboracer_navigation.overtake_common import (
    BoundaryProfile,
    OvertakeStateMachine,
    PlannerConfig,
    TrackModel,
    VehicleState,
    is_collision,
    load_boundary_profile,
    make_overtake_decision,
    predict_opponent,
    waypoint_lookahead_index,
    waypoint_pure_pursuit_command,
)
from autodrive_roboracer_navigation.overtake_planners import MPPIPlanner
from autodrive_roboracer_navigation.waypoint_io import load_waypoints


WAYPOINT_CSV = "waypoints/practice_centerline.csv"


def make_track():
    return TrackModel(load_waypoints(WAYPOINT_CSV))


def make_track_with_boundaries():
    waypoints = load_waypoints(WAYPOINT_CSV)
    boundary_profile = load_boundary_profile(
        "maps/practice_inner_wall.csv",
        "maps/practice_outer_wall.csv",
        waypoints,
    )
    return TrackModel(waypoints, boundary_profile=boundary_profile)


def make_track_with_side_clearances(left_clearance: float, right_clearance: float):
    waypoints = load_waypoints(WAYPOINT_CSV)
    boundary_profile = BoundaryProfile(
        s=waypoints.s,
        left_clearance=np.full_like(waypoints.s, left_clearance, dtype=float),
        right_clearance=np.full_like(waypoints.s, right_clearance, dtype=float),
    )
    return TrackModel(waypoints, boundary_profile=boundary_profile)


def test_progress_wraparound_forward_delta():
    track = make_track()
    assert math.isclose(track.forward_delta(track.total_length - 1.0, 1.0), 2.0, abs_tol=1e-6)
    assert track.signed_progress_jump(1.0, track.total_length - 1.0) < 0.0


def test_half_lap_ghost_offset_is_deterministic():
    track = make_track()
    ego_s = 2.0
    ghost_a = track.wrap_s(ego_s + 0.5 * track.total_length)
    ghost_b = track.wrap_s(ego_s + 0.5 * track.total_length)
    assert ghost_a == ghost_b


def test_overtake_trigger_uses_common_gap_and_closing_speed():
    track = make_track()
    cfg = PlannerConfig(trigger_gap=4.0, trigger_min_gap=0.4)
    ego = VehicleState(0.0, 0.0, 0.0, speed=1.2, progress=5.0, stamp=0.0)
    opp_pose = track.sample(7.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=0.7, progress=7.0, stamp=0.0)
    decision = make_overtake_decision(track, ego, opponent, cfg, opponent_speed=0.7)
    assert decision.active
    assert decision.side in (-1, 1)
    assert decision.desired_offset != 0.0


def test_opponent_prediction_advances_by_constant_speed():
    track = make_track()
    state = VehicleState(0.0, 0.0, 0.0, speed=0.5, progress=1.0, stamp=0.0)
    prediction = predict_opponent(track, state, speed=0.8, horizon_steps=4, dt=0.25)
    assert len(prediction.s) == 5
    assert math.isclose(track.forward_delta(prediction.s[0], prediction.s[-1]), 0.8, abs_tol=1e-6)


def test_waypoint_pure_pursuit_matches_standalone_target_selection():
    track = make_track()
    cfg = PlannerConfig(
        lookahead_distance=1.2,
        target_throttle=0.12,
        min_throttle=0.08,
        max_throttle=0.45,
        steering_gain=1.0,
        curvature_slowdown_gain=2.0,
    )
    pose = track.sample(8.35, offset=0.07)
    ego = VehicleState(pose.x, pose.y, pose.yaw + 0.08, speed=0.6, progress=pose.s, stamp=0.0)

    throttle, steering = waypoint_pure_pursuit_command(track, ego, cfg)

    dx_all = track.waypoints.x - ego.x
    dy_all = track.waypoints.y - ego.y
    nearest = int(np.argmin(dx_all * dx_all + dy_all * dy_all))
    target_idx = waypoint_lookahead_index(track, nearest, cfg.lookahead_distance)
    dx = float(track.waypoints.x[target_idx]) - ego.x
    dy = float(track.waypoints.y[target_idx]) - ego.y
    ld = max(math.hypot(dx, dy), 1e-3)
    alpha = math.atan2(dy, dx) - ego.yaw
    alpha = math.atan2(math.sin(alpha), math.cos(alpha))
    steering_angle = math.atan2(2.0 * cfg.wheelbase * math.sin(alpha), ld)
    expected_steering = cfg.steering_gain * steering_angle / cfg.steering_angle_at_command_one
    expected_steering = max(-cfg.max_steering, min(cfg.max_steering, expected_steering))
    expected_throttle = cfg.target_throttle / (
        1.0 + cfg.curvature_slowdown_gain * abs(float(track.waypoints.kappa[target_idx]))
    )
    expected_throttle = max(cfg.min_throttle, min(cfg.max_throttle, expected_throttle))

    assert math.isclose(steering, expected_steering, rel_tol=1e-12, abs_tol=1e-12)
    assert math.isclose(throttle, expected_throttle, rel_tol=1e-12, abs_tol=1e-12)


def test_distance_threshold_collision():
    assert is_collision(0.37, 0.38)
    assert not is_collision(0.39, 0.38)


def test_wall_boundary_profile_gives_centerline_margin():
    track = make_track_with_boundaries()
    cfg = PlannerConfig()
    center = track.sample(0.0)
    margin = track.wall_margin(center.x, center.y, cfg)
    assert track.has_boundaries
    assert margin.half_width > 0.35
    assert margin.margin > 0.0
    assert margin.left_margin > 0.0
    assert margin.right_margin > 0.0
    assert margin.cost == 0.0


def test_wall_boundary_profile_detects_outside_track():
    track = make_track_with_boundaries()
    cfg = PlannerConfig()
    s = 0.0
    outside = track.sample(s, offset=track.side_clearance(s, 1) + cfg.vehicle_half_width + cfg.wall_safety_margin + 0.05)
    margin = track.wall_margin(outside.x, outside.y, cfg)
    assert margin.margin < 0.0
    assert margin.left_margin < 0.0
    assert margin.cost == 0.0


def test_side_specific_boundaries_allow_only_wide_left_side():
    track = make_track_with_side_clearances(left_clearance=0.75, right_clearance=0.45)
    cfg = PlannerConfig(
        lane_offset=0.30,
        pass_clearance=0.32,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        vehicle_half_width=0.14,
    )
    ego_pose = track.sample(0.0)
    opponent_pose = track.sample(2.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=0.0, stamp=0.0)
    opponent = VehicleState(opponent_pose.x, opponent_pose.y, opponent_pose.yaw, speed=0.7, progress=2.0, stamp=0.0)

    left = make_overtake_decision(track, ego, opponent, cfg, opponent_speed=0.7, forced_side=1)
    right = make_overtake_decision(track, ego, opponent, cfg, opponent_speed=0.7, forced_side=-1)

    assert left.active
    assert left.side == 1
    assert not right.active
    assert "overtake_infeasible" in right.reason


def test_side_specific_boundaries_allow_only_wide_right_side():
    track = make_track_with_side_clearances(left_clearance=0.45, right_clearance=0.75)
    cfg = PlannerConfig(
        lane_offset=0.30,
        pass_clearance=0.32,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        vehicle_half_width=0.14,
    )
    ego_pose = track.sample(0.0)
    opponent_pose = track.sample(2.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=0.0, stamp=0.0)
    opponent = VehicleState(opponent_pose.x, opponent_pose.y, opponent_pose.yaw, speed=0.7, progress=2.0, stamp=0.0)

    left = make_overtake_decision(track, ego, opponent, cfg, opponent_speed=0.7, forced_side=1)
    right = make_overtake_decision(track, ego, opponent, cfg, opponent_speed=0.7, forced_side=-1)

    assert not left.active
    assert right.active
    assert right.side == -1


def test_overtake_side_selection_prefers_wider_available_side():
    track = make_track_with_side_clearances(left_clearance=0.70, right_clearance=1.05)
    cfg = PlannerConfig(
        lane_offset=0.30,
        pass_clearance=0.32,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        vehicle_half_width=0.14,
    )
    ego_pose = track.sample(0.0)
    opponent_pose = track.sample(2.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=0.0, stamp=0.0)
    opponent = VehicleState(opponent_pose.x, opponent_pose.y, opponent_pose.yaw, speed=0.7, progress=2.0, stamp=0.0)

    decision = make_overtake_decision(track, ego, opponent, cfg, opponent_speed=0.7)

    assert decision.active
    assert decision.side == -1


def test_side_specific_boundaries_block_both_narrow_sides():
    track = make_track_with_side_clearances(left_clearance=0.45, right_clearance=0.45)
    cfg = PlannerConfig(
        lane_offset=0.30,
        pass_clearance=0.32,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        vehicle_half_width=0.14,
    )
    ego_pose = track.sample(0.0)
    opponent_pose = track.sample(2.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=0.0, stamp=0.0)
    opponent = VehicleState(opponent_pose.x, opponent_pose.y, opponent_pose.yaw, speed=0.7, progress=2.0, stamp=0.0)

    decision = make_overtake_decision(track, ego, opponent, cfg, opponent_speed=0.7)

    assert not decision.active
    assert decision.desired_offset == 0.0
    assert "overtake_infeasible" in decision.reason


def test_mppi_rejects_rollout_outside_side_specific_boundary():
    track = make_track_with_side_clearances(left_clearance=0.50, right_clearance=0.50)
    cfg = PlannerConfig()
    planner = MPPIPlanner(track, cfg)
    pose = track.sample(0.0)
    outside = track.sample(0.25, offset=0.80)

    assert planner._has_boundary_violation(
        np.asarray([pose.x, outside.x], dtype=float),
        np.asarray([pose.y, outside.y], dtype=float),
    )


def test_overtake_trigger_is_blocked_when_wall_space_is_infeasible():
    track = make_track_with_boundaries()
    cfg = PlannerConfig(lane_offset=0.65, pass_clearance=0.55, trigger_gap=4.0, trigger_min_gap=0.4)
    ego_pose = track.sample(0.0)
    opponent_pose = track.sample(2.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=0.0, stamp=0.0)
    opponent = VehicleState(opponent_pose.x, opponent_pose.y, opponent_pose.yaw, speed=0.7, progress=2.0, stamp=0.0)
    decision = make_overtake_decision(track, ego, opponent, cfg, opponent_speed=0.7)
    assert not decision.active
    assert decision.desired_offset == 0.0
    assert "overtake_infeasible" in decision.reason


def test_overtake_state_machine_prepares_passes_returns_and_succeeds():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        pass_clearance_s=0.5,
        prepare_ramp_time=0.5,
        prepare_hold_time=0.1,
        return_ramp_time=0.5,
        success_hold_time=0.2,
        success_cooldown_time=0.5,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7
    opp_pose = track.sample(7.0)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=7.0, stamp=0.0)

    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    assert decision.active

    offset_pose = track.sample(5.8, offset=decision.side * cfg.lane_offset)
    ego = VehicleState(offset_pose.x, offset_pose.y, offset_pose.yaw, speed=1.2, progress=5.8, stamp=0.6)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.6)
    assert decision.phase == OvertakeStateMachine.PASSING
    assert math.isclose(abs(decision.target_lateral_offset), cfg.lane_offset, abs_tol=1e-6)

    ahead_pose = track.sample(7.7, offset=decision.side * cfg.lane_offset)
    ego = VehicleState(ahead_pose.x, ahead_pose.y, ahead_pose.yaw, speed=1.2, progress=7.7, stamp=1.0)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=1.0)
    assert decision.phase == OvertakeStateMachine.RETURN

    center_pose = track.sample(8.0)
    ego = VehicleState(center_pose.x, center_pose.y, center_pose.yaw, speed=1.2, progress=8.0, stamp=1.6)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=1.6)
    assert decision.phase == OvertakeStateMachine.RETURN

    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=1.9)
    assert decision.phase == OvertakeStateMachine.SUCCESS_COOLDOWN
    assert decision.overtake_success
    assert decision.success_count == 1


def test_overtake_state_machine_returns_when_passing_times_out():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        pass_clearance_s=0.5,
        prepare_ramp_time=0.5,
        prepare_hold_time=0.1,
        passing_timeout=0.5,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7
    opp_pose = track.sample(7.0)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=7.0, stamp=0.0)

    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    side = decision.side
    offset_pose = track.sample(5.8, offset=side * cfg.lane_offset)
    ego = VehicleState(offset_pose.x, offset_pose.y, offset_pose.yaw, speed=1.2, progress=5.8, stamp=0.6)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.6)
    assert decision.phase == OvertakeStateMachine.PASSING

    ego = VehicleState(offset_pose.x, offset_pose.y, offset_pose.yaw, speed=1.2, progress=5.8, stamp=1.2)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=1.2)

    assert decision.phase == OvertakeStateMachine.RETURN
    assert decision.active
    assert decision.reason == "pass_timeout_return"


def test_overtake_state_machine_holds_return_offset_when_opponent_close_overlap():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        pass_clearance_s=0.2,
        pass_abort_gap=0.24,
        prepare_ramp_time=0.1,
        prepare_hold_time=0.0,
        return_ramp_time=0.5,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7
    opponent_pose = track.sample(7.0)
    opponent = VehicleState(opponent_pose.x, opponent_pose.y, opponent_pose.yaw, speed=opponent_speed, progress=7.0, stamp=0.0)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)

    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    side = decision.side
    offset_pose = track.sample(5.5, offset=side * cfg.lane_offset)
    ego = VehicleState(offset_pose.x, offset_pose.y, offset_pose.yaw, speed=1.2, progress=5.5, stamp=0.2)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.2)
    assert decision.phase == OvertakeStateMachine.PASSING

    ahead_pose = track.sample(7.4, offset=side * cfg.lane_offset)
    ego = VehicleState(ahead_pose.x, ahead_pose.y, ahead_pose.yaw, speed=1.2, progress=7.4, stamp=0.4)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.4)
    assert decision.phase == OvertakeStateMachine.RETURN

    close_pose = track.sample(7.35, offset=side * (cfg.lane_offset - 0.08))
    close_opponent = VehicleState(
        close_pose.x,
        close_pose.y,
        close_pose.yaw,
        speed=opponent_speed,
        progress=7.35,
        stamp=0.7,
    )
    decision = sm.update(track, ego, close_opponent, cfg, opponent_speed, now=0.7)

    assert decision.phase == OvertakeStateMachine.RETURN
    assert decision.active
    assert decision.reason == "return_hold_close_overlap"
    assert math.isclose(abs(decision.target_lateral_offset), cfg.lane_offset, abs_tol=1e-6)


def test_overtake_state_machine_holds_return_offset_when_progress_overlap_is_close():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        pass_clearance_s=0.2,
        return_merge_guard_gap=0.55,
        prepare_ramp_time=0.1,
        prepare_hold_time=0.0,
        return_ramp_time=0.5,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7
    opponent_pose = track.sample(7.0)
    opponent = VehicleState(opponent_pose.x, opponent_pose.y, opponent_pose.yaw, speed=opponent_speed, progress=7.0, stamp=0.0)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)

    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    side = decision.side
    offset_pose = track.sample(5.5, offset=side * cfg.lane_offset)
    ego = VehicleState(offset_pose.x, offset_pose.y, offset_pose.yaw, speed=1.2, progress=5.5, stamp=0.2)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.2)
    assert decision.phase == OvertakeStateMachine.PASSING

    ahead_pose = track.sample(7.4, offset=side * cfg.lane_offset)
    ego = VehicleState(ahead_pose.x, ahead_pose.y, ahead_pose.yaw, speed=1.2, progress=7.4, stamp=0.4)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.4)
    assert decision.phase == OvertakeStateMachine.RETURN

    close_progress_pose = track.sample(7.65, offset=side * (cfg.lane_offset - 0.08))
    far_x = close_progress_pose.x + math.cos(close_progress_pose.yaw) * 2.0
    far_y = close_progress_pose.y + math.sin(close_progress_pose.yaw) * 2.0
    progress_close_opponent = VehicleState(
        far_x,
        far_y,
        close_progress_pose.yaw,
        speed=opponent_speed,
        progress=7.65,
        stamp=0.7,
    )
    decision = sm.update(track, ego, progress_close_opponent, cfg, opponent_speed, now=0.7)

    assert decision.phase == OvertakeStateMachine.RETURN
    assert decision.active
    assert decision.reason == "return_hold_close_overlap"
    assert math.isclose(abs(decision.target_lateral_offset), cfg.lane_offset, abs_tol=1e-6)


def test_overtake_state_machine_trails_when_progress_overlap_is_close_even_if_xy_distance_is_large():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        trigger_gap=4.0,
        trigger_min_gap=0.18,
        lateral_offset_tolerance=0.06,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7
    ego_pose = track.sample(7.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.0, progress=7.0, stamp=0.0)
    opponent_pose = track.sample(7.05, offset=cfg.opponent_collision_distance + 0.03)
    far_x = opponent_pose.x + math.cos(opponent_pose.yaw) * 2.0
    far_y = opponent_pose.y + math.sin(opponent_pose.yaw) * 2.0
    opponent = VehicleState(far_x, far_y, opponent_pose.yaw, speed=opponent_speed, progress=7.05, stamp=0.0)

    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)

    assert decision.phase == OvertakeStateMachine.TRAILING
    assert not decision.active
    assert decision.reason.startswith("trail_opponent_")


def test_overtake_state_machine_aborts_when_target_pulls_away_before_pass():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        prepare_ramp_time=0.5,
        prepare_hold_time=0.1,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7
    opp_pose = track.sample(7.0)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=7.0, stamp=0.0)

    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    assert decision.active

    far_opp_pose = track.sample(13.5)
    ego_pose = track.sample(5.3)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=0.5, progress=5.3, stamp=0.2)
    opponent = VehicleState(far_opp_pose.x, far_opp_pose.y, far_opp_pose.yaw, speed=opponent_speed, progress=13.5, stamp=0.2)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.2)

    assert decision.phase == OvertakeStateMachine.FOLLOW
    assert not decision.active
    assert decision.target_lateral_offset == 0.0
    assert decision.reason.startswith("abort_pass_target_lost_")


def test_overtake_state_machine_trails_until_overtake_trigger_is_ready():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        closing_speed_margin=0.05,
        prepare_ramp_time=0.5,
        prepare_hold_time=0.1,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7

    opp_pose = track.sample(7.0)
    ego_pose = track.sample(5.0)
    slow_ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=0.6, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=7.0, stamp=0.0)

    decision = sm.update(track, slow_ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.TRAILING
    assert not decision.active
    assert decision.reason.startswith("trail_opponent_")

    fast_ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.2)
    decision = sm.update(track, fast_ego, opponent, cfg, opponent_speed, now=0.2)
    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    assert decision.active
    assert decision.side in (-1, 1)
    assert decision.reason == "prepare_pass_ramp"


def test_overtake_state_machine_prepares_after_trailing_delay_without_closing():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        pass_abort_gap=1.2,
        closing_speed_margin=0.05,
        trailing_prepare_time=1.0,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7

    opp_pose = track.sample(7.0)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=0.6, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=7.0, stamp=0.0)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.TRAILING
    assert not decision.active

    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=1.2)
    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    assert decision.active
    assert decision.reason == "prepare_pass_ramp"


def test_overtake_state_machine_requires_safe_gap_before_pass():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        pass_abort_gap=1.2,
        closing_speed_margin=0.05,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7

    opp_pose = track.sample(6.0)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=6.0, stamp=0.0)

    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.TRAILING
    assert not decision.active


def test_overtake_state_machine_aborts_pass_when_gap_gets_too_small():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        pass_abort_gap=1.2,
        prepare_ramp_time=0.5,
        prepare_hold_time=0.1,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7

    opp_pose = track.sample(6.5)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=6.5, stamp=0.0)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    assert decision.active

    close_pose = track.sample(5.9)
    ego_pose = track.sample(5.1)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.1, stamp=0.2)
    opponent = VehicleState(close_pose.x, close_pose.y, close_pose.yaw, speed=opponent_speed, progress=5.9, stamp=0.2)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.2)

    assert decision.phase == OvertakeStateMachine.TRAILING
    assert not decision.active
    assert decision.reason.startswith("abort_pass_too_close_")


def test_overtake_state_machine_holds_offset_on_close_prepare_abort_when_enabled():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        pass_abort_gap=1.2,
        prepare_ramp_time=0.5,
        prepare_hold_time=0.1,
        prepare_abort_hold_enabled=True,
        prepare_abort_hold_distance=1.0,
        prepare_abort_hold_lateral_sep=0.45,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7

    opp_pose = track.sample(6.5)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=6.5, stamp=0.0)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    side = decision.side

    close_pose = track.sample(5.9)
    ego_pose = track.sample(5.1)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.1, stamp=0.2)
    opponent = VehicleState(close_pose.x, close_pose.y, close_pose.yaw, speed=opponent_speed, progress=5.9, stamp=0.2)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.2)

    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    assert decision.active
    assert decision.side == side
    assert decision.reason.startswith("prepare_abort_hold_close_")
    assert math.isclose(decision.target_lateral_offset, side * cfg.lane_offset, abs_tol=1e-6)


def test_overtake_state_machine_allows_close_gap_after_offset_reached():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        pass_abort_gap=1.2,
        prepare_ramp_time=0.5,
        prepare_hold_time=0.5,
        lateral_offset_tolerance=0.05,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7

    opp_pose = track.sample(6.5)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=6.5, stamp=0.0)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.PREPARE_PASS

    offset_pose = track.sample(5.2, offset=cfg.lane_offset)
    close_opp_pose = track.sample(6.0)
    ego = VehicleState(offset_pose.x, offset_pose.y, offset_pose.yaw, speed=1.2, progress=5.2, stamp=1.1)
    opponent = VehicleState(
        close_opp_pose.x,
        close_opp_pose.y,
        close_opp_pose.yaw,
        speed=opponent_speed,
        progress=6.0,
        stamp=1.1,
    )
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=1.1)

    assert decision.phase == OvertakeStateMachine.PASSING
    assert decision.active
    assert decision.reason == "passing_hold_offset"


def test_overtake_state_machine_requires_lateral_sep_even_when_offset_reached():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        pass_abort_gap=1.2,
        prepare_ramp_time=0.5,
        prepare_hold_time=0.5,
        lateral_offset_tolerance=0.05,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7

    opp_pose = track.sample(6.5)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=6.5, stamp=0.0)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    side = decision.side

    offset_pose = track.sample(5.2, offset=side * cfg.lane_offset)
    adjacent_opp_pose = track.sample(6.0, offset=side * (cfg.lane_offset - 0.13))
    ego = VehicleState(offset_pose.x, offset_pose.y, offset_pose.yaw, speed=1.2, progress=5.2, stamp=1.1)
    opponent = VehicleState(
        adjacent_opp_pose.x,
        adjacent_opp_pose.y,
        adjacent_opp_pose.yaw,
        speed=opponent_speed,
        progress=6.0,
        stamp=1.1,
    )
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=1.1)

    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    assert decision.active
    assert decision.reason == "prepare_pass_wait_lateral_sep"
    assert math.isclose(decision.target_lateral_offset, side * cfg.lane_offset, abs_tol=1e-6)


def test_overtake_state_machine_waits_for_lateral_sep_before_timed_passing():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        pass_abort_gap=0.35,
        prepare_ramp_time=0.2,
        prepare_hold_time=0.2,
        lateral_offset_tolerance=0.05,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7

    opp_pose = track.sample(7.0)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=7.0, stamp=0.0)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    side = decision.side

    lagging_pose = track.sample(5.6, offset=side * 0.08)
    close_opp_pose = track.sample(6.2)
    ego = VehicleState(lagging_pose.x, lagging_pose.y, lagging_pose.yaw, speed=1.2, progress=5.6, stamp=0.5)
    opponent = VehicleState(
        close_opp_pose.x,
        close_opp_pose.y,
        close_opp_pose.yaw,
        speed=opponent_speed,
        progress=6.2,
        stamp=0.5,
    )
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.5)

    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    assert decision.active
    assert decision.reason == "prepare_pass_wait_lateral_sep"
    assert math.isclose(decision.target_lateral_offset, side * cfg.lane_offset, abs_tol=1e-6)


def test_overtake_state_machine_allows_gap_crossing_in_pass_lane():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        pass_abort_gap=1.2,
        prepare_ramp_time=0.5,
        prepare_hold_time=0.5,
        lateral_offset_tolerance=0.05,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7

    opp_pose = track.sample(6.5)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=6.5, stamp=0.0)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    side = decision.side

    offset_pose = track.sample(5.2, offset=side * cfg.lane_offset)
    close_opp_pose = track.sample(6.0)
    ego = VehicleState(offset_pose.x, offset_pose.y, offset_pose.yaw, speed=1.2, progress=5.2, stamp=0.6)
    opponent = VehicleState(close_opp_pose.x, close_opp_pose.y, close_opp_pose.yaw, speed=opponent_speed, progress=6.0, stamp=0.6)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.6)
    assert decision.phase == OvertakeStateMachine.PASSING

    crossing_opp_pose = track.sample(5.45)
    ego = VehicleState(offset_pose.x, offset_pose.y, offset_pose.yaw, speed=1.2, progress=5.2, stamp=0.8)
    opponent = VehicleState(
        crossing_opp_pose.x,
        crossing_opp_pose.y,
        crossing_opp_pose.yaw,
        speed=opponent_speed,
        progress=5.45,
        stamp=0.8,
    )
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.8)

    assert decision.phase == OvertakeStateMachine.PASSING
    assert decision.active
    assert decision.forward_gap < cfg.trigger_min_gap
    assert not decision.reason.startswith("abort_pass_gap_below_min")


def test_overtake_state_machine_exits_trailing_when_opponent_leaves_window():
    track = make_track()
    cfg = PlannerConfig(trigger_gap=4.0, trigger_min_gap=0.4, closing_speed_margin=0.05)
    sm = OvertakeStateMachine()
    opponent_speed = 0.7

    opp_pose = track.sample(7.0)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=0.6, progress=5.0, stamp=0.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=7.0, stamp=0.0)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.TRAILING

    far_pose = track.sample(12.0)
    far_opponent = VehicleState(
        far_pose.x,
        far_pose.y,
        far_pose.yaw,
        speed=opponent_speed,
        progress=12.0,
        stamp=0.2,
    )
    decision = sm.update(track, ego, far_opponent, cfg, opponent_speed, now=0.2)
    assert decision.phase == OvertakeStateMachine.FOLLOW
    assert not decision.active
    assert decision.reason.startswith("trail_complete_")


def test_overtake_state_machine_aborts_stuck_return_to_inactive():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        trigger_gap=4.0,
        trigger_min_gap=0.4,
        pass_abort_gap=0.35,
        prepare_ramp_time=0.1,
        prepare_hold_time=0.0,
        passing_timeout=0.2,
        return_gap_timeout=0.3,
        pass_clearance_s=0.8,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7

    opp_pose = track.sample(7.0)
    opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=7.0, stamp=0.0)
    ego_pose = track.sample(5.0)
    ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=5.0, stamp=0.0)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.0)
    assert decision.phase == OvertakeStateMachine.PREPARE_PASS
    side = decision.side

    offset_pose = track.sample(5.2, offset=side * cfg.lane_offset)
    ego = VehicleState(offset_pose.x, offset_pose.y, offset_pose.yaw, speed=1.2, progress=5.2, stamp=0.2)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.2)
    assert decision.phase == OvertakeStateMachine.PASSING

    clear_pose = track.sample(7.9, offset=side * cfg.lane_offset)
    ego = VehicleState(clear_pose.x, clear_pose.y, clear_pose.yaw, speed=1.2, progress=7.9, stamp=0.5)
    decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=0.5)
    assert decision.phase == OvertakeStateMachine.RETURN

    blocking_pose = track.sample(8.2)
    blocking_opponent = VehicleState(
        blocking_pose.x,
        blocking_pose.y,
        blocking_pose.yaw,
        speed=opponent_speed,
        progress=8.2,
        stamp=0.9,
    )
    decision = sm.update(track, ego, blocking_opponent, cfg, opponent_speed, now=0.9)
    assert decision.phase in (OvertakeStateMachine.FOLLOW, OvertakeStateMachine.TRAILING)
    assert not decision.active
    assert decision.reason == "return_abort_gap_not_held"


def test_overtake_state_machine_rearms_for_next_overtake_after_success_cooldown():
    track = make_track()
    cfg = PlannerConfig(
        lane_offset=0.3,
        pass_clearance_s=0.5,
        prepare_ramp_time=0.5,
        prepare_hold_time=0.1,
        return_ramp_time=0.5,
        success_hold_time=0.2,
        success_cooldown_time=0.5,
    )
    sm = OvertakeStateMachine()
    opponent_speed = 0.7

    def complete_overtake(start_s: float, opponent_s: float, start_time: float, expected_count: int):
        opp_pose = track.sample(opponent_s)
        ego_pose = track.sample(start_s)
        opponent = VehicleState(opp_pose.x, opp_pose.y, opp_pose.yaw, speed=opponent_speed, progress=opponent_s, stamp=start_time)
        ego = VehicleState(ego_pose.x, ego_pose.y, ego_pose.yaw, speed=1.2, progress=start_s, stamp=start_time)

        decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=start_time)
        assert decision.phase == OvertakeStateMachine.PREPARE_PASS
        assert decision.active
        side = decision.side

        offset_pose = track.sample(start_s + 0.8, offset=side * cfg.lane_offset)
        ego = VehicleState(offset_pose.x, offset_pose.y, offset_pose.yaw, speed=1.2, progress=start_s + 0.8, stamp=start_time + 0.6)
        decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=start_time + 0.6)
        assert decision.phase == OvertakeStateMachine.PASSING

        ahead_s = opponent_s + cfg.pass_clearance_s + 0.2
        ahead_pose = track.sample(ahead_s, offset=side * cfg.lane_offset)
        ego = VehicleState(ahead_pose.x, ahead_pose.y, ahead_pose.yaw, speed=1.2, progress=ahead_s, stamp=start_time + 1.0)
        decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=start_time + 1.0)
        assert decision.phase == OvertakeStateMachine.RETURN

        center_pose = track.sample(ahead_s + 0.1)
        ego = VehicleState(center_pose.x, center_pose.y, center_pose.yaw, speed=1.2, progress=ahead_s + 0.1, stamp=start_time + 1.6)
        decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=start_time + 1.6)
        assert decision.phase == OvertakeStateMachine.RETURN

        decision = sm.update(track, ego, opponent, cfg, opponent_speed, now=start_time + 1.9)
        assert decision.phase == OvertakeStateMachine.SUCCESS_COOLDOWN
        assert decision.overtake_success
        assert decision.success_count == expected_count
        return ego

    ego_after_first = complete_overtake(5.0, 7.0, 0.0, expected_count=1)

    next_opp_pose = track.sample(10.0)
    next_opponent = VehicleState(next_opp_pose.x, next_opp_pose.y, next_opp_pose.yaw, speed=opponent_speed, progress=10.0, stamp=2.5)
    decision = sm.update(track, ego_after_first, next_opponent, cfg, opponent_speed, now=2.5)
    assert decision.phase == OvertakeStateMachine.FOLLOW
    assert not decision.active
    assert decision.success_count == 1

    complete_overtake(10.0, 12.0, 2.6, expected_count=2)
