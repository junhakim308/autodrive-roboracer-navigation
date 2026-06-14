from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import EmitEvent
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import PathJoinSubstitution
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    waypoint_csv = LaunchConfiguration("waypoint_csv")
    planner_type = LaunchConfiguration("planner_type")
    duration_sec = LaunchConfiguration("duration_sec")
    forced_side = LaunchConfiguration("forced_side")
    ghost_speed = LaunchConfiguration("ghost_speed")
    ghost_progress_offset_ratio = LaunchConfiguration("ghost_progress_offset_ratio")
    ghost_progress_offset_m = LaunchConfiguration("ghost_progress_offset_m")
    ghost_start_s = LaunchConfiguration("ghost_start_s")
    startup_hold_sec = LaunchConfiguration("startup_hold_sec")
    collision_distance = LaunchConfiguration("collision_distance")
    near_miss_distance = LaunchConfiguration("near_miss_distance")
    lane_offset = LaunchConfiguration("lane_offset")
    pass_clearance = LaunchConfiguration("pass_clearance")
    inner_wall_csv = LaunchConfiguration("inner_wall_csv")
    outer_wall_csv = LaunchConfiguration("outer_wall_csv")
    vehicle_half_width = LaunchConfiguration("vehicle_half_width")
    wall_safety_margin = LaunchConfiguration("wall_safety_margin")
    wall_hard_margin = LaunchConfiguration("wall_hard_margin")
    wall_soft_margin = LaunchConfiguration("wall_soft_margin")
    boundary_soft_guard_active_only = LaunchConfiguration("boundary_soft_guard_active_only")
    wall_soft_weight = LaunchConfiguration("wall_soft_weight")
    wall_collision_cost = LaunchConfiguration("wall_collision_cost")
    overtake_wall_margin = LaunchConfiguration("overtake_wall_margin")
    overtake_feasibility_extra_distance = LaunchConfiguration("overtake_feasibility_extra_distance")
    overtake_feasibility_step = LaunchConfiguration("overtake_feasibility_step")
    trigger_gap = LaunchConfiguration("trigger_gap")
    trigger_min_gap = LaunchConfiguration("trigger_min_gap")
    pass_abort_gap = LaunchConfiguration("pass_abort_gap")
    closing_speed_margin = LaunchConfiguration("closing_speed_margin")
    pass_clearance_s = LaunchConfiguration("pass_clearance_s")
    return_gap_timeout = LaunchConfiguration("return_gap_timeout")
    trailing_prepare_time = LaunchConfiguration("trailing_prepare_time")
    prepare_ramp_time = LaunchConfiguration("prepare_ramp_time")
    prepare_hold_time = LaunchConfiguration("prepare_hold_time")
    passing_timeout = LaunchConfiguration("passing_timeout")
    return_ramp_time = LaunchConfiguration("return_ramp_time")
    success_hold_time = LaunchConfiguration("success_hold_time")
    success_cooldown_time = LaunchConfiguration("success_cooldown_time")
    lateral_offset_tolerance = LaunchConfiguration("lateral_offset_tolerance")
    opponent_collision_distance = LaunchConfiguration("opponent_collision_distance")
    opponent_soft_distance = LaunchConfiguration("opponent_soft_distance")
    opponent_brake_throttle = LaunchConfiguration("opponent_brake_throttle")
    opponent_brake_min_ratio = LaunchConfiguration("opponent_brake_min_ratio")
    brake_release_speed = LaunchConfiguration("brake_release_speed")
    allow_reverse = LaunchConfiguration("allow_reverse")
    opponent_hard_stop_distance = LaunchConfiguration("opponent_hard_stop_distance")
    active_opponent_hard_stop_distance = LaunchConfiguration("active_opponent_hard_stop_distance")
    active_released_hard_stop_distance = LaunchConfiguration("active_released_hard_stop_distance")
    active_release_lateral_offset = LaunchConfiguration("active_release_lateral_offset")
    active_side_by_side_crawl_throttle = LaunchConfiguration("active_side_by_side_crawl_throttle")
    active_side_by_side_min_distance = LaunchConfiguration("active_side_by_side_min_distance")
    opponent_hard_stop_extra_distance = LaunchConfiguration("opponent_hard_stop_extra_distance")
    active_side_by_side_extra_distance = LaunchConfiguration("active_side_by_side_extra_distance")
    return_merge_guard_gap = LaunchConfiguration("return_merge_guard_gap")
    return_merge_guard_distance = LaunchConfiguration("return_merge_guard_distance")
    return_overlap_crawl_throttle = LaunchConfiguration("return_overlap_crawl_throttle")
    mpcc_return_overlap_crawl_throttle = LaunchConfiguration("mpcc_return_overlap_crawl_throttle")
    mppi_return_nominal_close_hold_enabled = LaunchConfiguration("mppi_return_nominal_close_hold_enabled")
    mppi_return_nominal_close_hold_distance = LaunchConfiguration("mppi_return_nominal_close_hold_distance")
    mppi_return_nominal_close_hold_gap = LaunchConfiguration("mppi_return_nominal_close_hold_gap")
    mppi_return_nominal_close_hold_lateral_sep = LaunchConfiguration("mppi_return_nominal_close_hold_lateral_sep")
    mppi_return_nominal_close_hold_min_speed = LaunchConfiguration("mppi_return_nominal_close_hold_min_speed")
    mppi_return_nominal_close_hold_throttle_cap = LaunchConfiguration("mppi_return_nominal_close_hold_throttle_cap")
    mppi_return_brake_guard_crawl_suppress_enabled = LaunchConfiguration(
        "mppi_return_brake_guard_crawl_suppress_enabled"
    )
    mppi_return_brake_guard_crawl_suppress_distance = LaunchConfiguration(
        "mppi_return_brake_guard_crawl_suppress_distance"
    )
    active_keepout_distance = LaunchConfiguration("active_keepout_distance")
    active_keepout_lateral_sep = LaunchConfiguration("active_keepout_lateral_sep")
    active_keepout_throttle_cap = LaunchConfiguration("active_keepout_throttle_cap")
    mpcc_active_keepout_distance = LaunchConfiguration("mpcc_active_keepout_distance")
    mpcc_active_keepout_lateral_sep = LaunchConfiguration("mpcc_active_keepout_lateral_sep")
    active_close_coast_distance = LaunchConfiguration("active_close_coast_distance")
    active_close_coast_gap = LaunchConfiguration("active_close_coast_gap")
    active_close_coast_lateral_sep = LaunchConfiguration("active_close_coast_lateral_sep")
    active_close_coast_throttle_cap = LaunchConfiguration("active_close_coast_throttle_cap")
    mppi_active_close_coast_distance = LaunchConfiguration("mppi_active_close_coast_distance")
    mppi_active_close_coast_gap = LaunchConfiguration("mppi_active_close_coast_gap")
    mppi_pass_close_hold_enabled = LaunchConfiguration("mppi_pass_close_hold_enabled")
    mppi_pass_close_hold_gap = LaunchConfiguration("mppi_pass_close_hold_gap")
    mppi_pass_close_hold_lateral_sep = LaunchConfiguration("mppi_pass_close_hold_lateral_sep")
    mppi_pass_close_hold_distance = LaunchConfiguration("mppi_pass_close_hold_distance")
    mppi_pass_close_hold_throttle_cap = LaunchConfiguration("mppi_pass_close_hold_throttle_cap")
    active_close_lookahead = LaunchConfiguration("active_close_lookahead")
    active_close_steering_gain = LaunchConfiguration("active_close_steering_gain")
    wrap_behind_escape_distance = LaunchConfiguration("wrap_behind_escape_distance")
    wrap_behind_escape_throttle = LaunchConfiguration("wrap_behind_escape_throttle")
    lateral_setup_min_sep = LaunchConfiguration("lateral_setup_min_sep")
    lateral_setup_distance = LaunchConfiguration("lateral_setup_distance")
    lateral_setup_throttle_cap = LaunchConfiguration("lateral_setup_throttle_cap")
    lateral_setup_lookahead = LaunchConfiguration("lateral_setup_lookahead")
    lateral_setup_steering_gain = LaunchConfiguration("lateral_setup_steering_gain")
    prepare_close_throttle_cap = LaunchConfiguration("prepare_close_throttle_cap")
    prepare_close_distance = LaunchConfiguration("prepare_close_distance")
    prepare_close_lateral_sep = LaunchConfiguration("prepare_close_lateral_sep")
    mpcc_prepare_abort_hold_enabled = LaunchConfiguration("mpcc_prepare_abort_hold_enabled")
    mpcc_prepare_abort_hold_distance = LaunchConfiguration("mpcc_prepare_abort_hold_distance")
    mpcc_prepare_abort_hold_lateral_sep = LaunchConfiguration("mpcc_prepare_abort_hold_lateral_sep")
    mppi_prepare_ramp_time = LaunchConfiguration("mppi_prepare_ramp_time")
    mppi_prepare_hold_time = LaunchConfiguration("mppi_prepare_hold_time")
    mppi_prepare_close_throttle_cap = LaunchConfiguration("mppi_prepare_close_throttle_cap")
    mppi_prepare_close_lateral_sep = LaunchConfiguration("mppi_prepare_close_lateral_sep")
    mpcc_pass_close_hold_enabled = LaunchConfiguration("mpcc_pass_close_hold_enabled")
    mpcc_pass_close_hold_gap = LaunchConfiguration("mpcc_pass_close_hold_gap")
    mpcc_pass_close_hold_lateral_sep = LaunchConfiguration("mpcc_pass_close_hold_lateral_sep")
    mpcc_pass_close_hold_distance = LaunchConfiguration("mpcc_pass_close_hold_distance")
    mpcc_pass_close_hold_throttle_cap = LaunchConfiguration("mpcc_pass_close_hold_throttle_cap")
    opponent_guard_lookahead = LaunchConfiguration("opponent_guard_lookahead")
    opponent_guard_steering_gain = LaunchConfiguration("opponent_guard_steering_gain")
    trailing_follow_throttle = LaunchConfiguration("trailing_follow_throttle")
    mpcc_contour_weight = LaunchConfiguration("mpcc_contour_weight")
    mpcc_lag_weight = LaunchConfiguration("mpcc_lag_weight")
    mpcc_speed_weight = LaunchConfiguration("mpcc_speed_weight")
    mpcc_progress_weight = LaunchConfiguration("mpcc_progress_weight")
    mpcc_control_weight = LaunchConfiguration("mpcc_control_weight")
    mpcc_control_rate_weight = LaunchConfiguration("mpcc_control_rate_weight")
    mpcc_obstacle_slack_weight = LaunchConfiguration("mpcc_obstacle_slack_weight")
    opponent_planning_clearance_margin = LaunchConfiguration("opponent_planning_clearance_margin")
    mppi_progress_weight = LaunchConfiguration("mppi_progress_weight")
    mppi_pass_ahead_weight = LaunchConfiguration("mppi_pass_ahead_weight")
    mppi_close_safety_enabled = LaunchConfiguration("mppi_close_safety_enabled")
    mppi_close_safety_distance = LaunchConfiguration("mppi_close_safety_distance")
    mppi_close_safety_gap = LaunchConfiguration("mppi_close_safety_gap")
    mppi_close_safety_lateral_sep = LaunchConfiguration("mppi_close_safety_lateral_sep")
    active_min_throttle = LaunchConfiguration("active_min_throttle")
    passing_safe_min_throttle = LaunchConfiguration("passing_safe_min_throttle")
    passing_boost_min_distance = LaunchConfiguration("passing_boost_min_distance")
    boundary_recovery_throttle_scale = LaunchConfiguration("boundary_recovery_throttle_scale")
    boundary_recovery_offset = LaunchConfiguration("boundary_recovery_offset")
    boundary_recovery_lookahead = LaunchConfiguration("boundary_recovery_lookahead")
    boundary_recovery_steering_gain = LaunchConfiguration("boundary_recovery_steering_gain")
    target_throttle = LaunchConfiguration("target_throttle")
    min_throttle = LaunchConfiguration("min_throttle")
    max_throttle = LaunchConfiguration("max_throttle")
    normal_target_throttle = LaunchConfiguration("normal_target_throttle")
    normal_min_throttle = LaunchConfiguration("normal_min_throttle")
    normal_max_throttle = LaunchConfiguration("normal_max_throttle")
    normal_low_speed_throttle_floor = LaunchConfiguration("normal_low_speed_throttle_floor")
    normal_low_speed_floor_speed = LaunchConfiguration("normal_low_speed_floor_speed")
    lookahead_distance = LaunchConfiguration("lookahead_distance")
    steering_gain = LaunchConfiguration("steering_gain")
    curvature_slowdown_gain = LaunchConfiguration("curvature_slowdown_gain")
    results_dir = LaunchConfiguration("results_dir")
    collision_recovery_reset_enabled = LaunchConfiguration("collision_recovery_reset_enabled")
    collision_recovery_cooldown_sec = LaunchConfiguration("collision_recovery_cooldown_sec")
    collision_recovery_stop_sec = LaunchConfiguration("collision_recovery_stop_sec")
    collision_recovery_wall_ignore_sec = LaunchConfiguration("collision_recovery_wall_ignore_sec")
    stuck_recovery_reset_enabled = LaunchConfiguration("stuck_recovery_reset_enabled")
    stuck_recovery_start_grace_sec = LaunchConfiguration("stuck_recovery_start_grace_sec")
    stuck_recovery_after_sec = LaunchConfiguration("stuck_recovery_after_sec")
    stuck_recovery_cooldown_sec = LaunchConfiguration("stuck_recovery_cooldown_sec")
    stuck_recovery_speed_threshold = LaunchConfiguration("stuck_recovery_speed_threshold")
    stuck_recovery_progress_epsilon = LaunchConfiguration("stuck_recovery_progress_epsilon")
    stuck_recovery_min_throttle = LaunchConfiguration("stuck_recovery_min_throttle")
    boundary_trap_recovery_enabled = LaunchConfiguration("boundary_trap_recovery_enabled")
    boundary_trap_recovery_after_sec = LaunchConfiguration("boundary_trap_recovery_after_sec")
    boundary_trap_recovery_cooldown_sec = LaunchConfiguration("boundary_trap_recovery_cooldown_sec")
    boundary_trap_speed_threshold = LaunchConfiguration("boundary_trap_speed_threshold")
    boundary_trap_progress_epsilon = LaunchConfiguration("boundary_trap_progress_epsilon")
    initial_reset_enabled = LaunchConfiguration("initial_reset_enabled")
    initial_reset_pulse_sec = LaunchConfiguration("initial_reset_pulse_sec")
    initial_reset_repeats = LaunchConfiguration("initial_reset_repeats")
    initial_reset_between_sec = LaunchConfiguration("initial_reset_between_sec")
    startup_warmup_enabled = LaunchConfiguration("startup_warmup_enabled")
    startup_ready_speed_threshold = LaunchConfiguration("startup_ready_speed_threshold")
    startup_ready_progress_m = LaunchConfiguration("startup_ready_progress_m")
    startup_unstick_after_sec = LaunchConfiguration("startup_unstick_after_sec")
    startup_unstick_cooldown_sec = LaunchConfiguration("startup_unstick_cooldown_sec")
    startup_warmup_timeout_sec = LaunchConfiguration("startup_warmup_timeout_sec")
    min_valid_progress_m = LaunchConfiguration("min_valid_progress_m")
    min_overtake_ego_progress_m = LaunchConfiguration("min_overtake_ego_progress_m")
    visualize_rollouts = LaunchConfiguration("visualize_rollouts")
    visualize_walls = LaunchConfiguration("visualize_walls")
    frame_id = LaunchConfiguration("frame_id")
    publish_rviz_tf = LaunchConfiguration("publish_rviz_tf")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    ghost_node = Node(
        package="autodrive_roboracer_navigation",
        executable="ghost_opponent_node",
        name="ghost_opponent_node",
        output="screen",
        parameters=[{
            "waypoint_csv": waypoint_csv,
            "ghost_speed": ParameterValue(ghost_speed, value_type=float),
            "ghost_progress_offset_ratio": ParameterValue(ghost_progress_offset_ratio, value_type=float),
            "ghost_progress_offset_m": ParameterValue(ghost_progress_offset_m, value_type=float),
            "ghost_start_s": ParameterValue(ghost_start_s, value_type=float),
        }],
    )
    controller_node = Node(
        package="autodrive_roboracer_navigation",
        executable="overtaking_controller",
        name="overtaking_controller",
        output="screen",
        parameters=[{
            "planner_type": planner_type,
            "waypoint_csv": waypoint_csv,
            "ghost_speed": ParameterValue(ghost_speed, value_type=float),
            "startup_hold_sec": ParameterValue(startup_hold_sec, value_type=float),
            "forced_side": ParameterValue(forced_side, value_type=int),
            "target_throttle": ParameterValue(target_throttle, value_type=float),
            "min_throttle": ParameterValue(min_throttle, value_type=float),
            "max_throttle": ParameterValue(max_throttle, value_type=float),
            "normal_target_throttle": ParameterValue(normal_target_throttle, value_type=float),
            "normal_min_throttle": ParameterValue(normal_min_throttle, value_type=float),
            "normal_max_throttle": ParameterValue(normal_max_throttle, value_type=float),
            "normal_low_speed_throttle_floor": ParameterValue(normal_low_speed_throttle_floor, value_type=float),
            "normal_low_speed_floor_speed": ParameterValue(normal_low_speed_floor_speed, value_type=float),
            "lookahead_distance": ParameterValue(lookahead_distance, value_type=float),
            "steering_gain": ParameterValue(steering_gain, value_type=float),
            "curvature_slowdown_gain": ParameterValue(curvature_slowdown_gain, value_type=float),
            "lane_offset": ParameterValue(lane_offset, value_type=float),
            "pass_clearance": ParameterValue(pass_clearance, value_type=float),
            "inner_wall_csv": inner_wall_csv,
            "outer_wall_csv": outer_wall_csv,
            "vehicle_half_width": ParameterValue(vehicle_half_width, value_type=float),
            "wall_safety_margin": ParameterValue(wall_safety_margin, value_type=float),
            "wall_hard_margin": ParameterValue(wall_hard_margin, value_type=float),
            "wall_soft_margin": ParameterValue(wall_soft_margin, value_type=float),
            "boundary_soft_guard_active_only": ParameterValue(boundary_soft_guard_active_only, value_type=bool),
            "wall_soft_weight": ParameterValue(wall_soft_weight, value_type=float),
            "wall_collision_cost": ParameterValue(wall_collision_cost, value_type=float),
            "overtake_wall_margin": ParameterValue(overtake_wall_margin, value_type=float),
            "overtake_feasibility_extra_distance": ParameterValue(overtake_feasibility_extra_distance, value_type=float),
            "overtake_feasibility_step": ParameterValue(overtake_feasibility_step, value_type=float),
            "trigger_gap": ParameterValue(trigger_gap, value_type=float),
            "trigger_min_gap": ParameterValue(trigger_min_gap, value_type=float),
            "pass_abort_gap": ParameterValue(pass_abort_gap, value_type=float),
            "closing_speed_margin": ParameterValue(closing_speed_margin, value_type=float),
            "pass_clearance_s": ParameterValue(pass_clearance_s, value_type=float),
            "return_gap_timeout": ParameterValue(return_gap_timeout, value_type=float),
            "trailing_prepare_time": ParameterValue(trailing_prepare_time, value_type=float),
            "prepare_ramp_time": ParameterValue(prepare_ramp_time, value_type=float),
            "prepare_hold_time": ParameterValue(prepare_hold_time, value_type=float),
            "passing_timeout": ParameterValue(passing_timeout, value_type=float),
            "return_ramp_time": ParameterValue(return_ramp_time, value_type=float),
            "success_hold_time": ParameterValue(success_hold_time, value_type=float),
            "success_cooldown_time": ParameterValue(success_cooldown_time, value_type=float),
            "lateral_offset_tolerance": ParameterValue(lateral_offset_tolerance, value_type=float),
            "opponent_collision_distance": ParameterValue(opponent_collision_distance, value_type=float),
            "opponent_soft_distance": ParameterValue(opponent_soft_distance, value_type=float),
            "opponent_brake_throttle": ParameterValue(opponent_brake_throttle, value_type=float),
            "opponent_brake_min_ratio": ParameterValue(opponent_brake_min_ratio, value_type=float),
            "brake_release_speed": ParameterValue(brake_release_speed, value_type=float),
            "allow_reverse": ParameterValue(allow_reverse, value_type=bool),
            "opponent_hard_stop_distance": ParameterValue(opponent_hard_stop_distance, value_type=float),
            "active_opponent_hard_stop_distance": ParameterValue(active_opponent_hard_stop_distance, value_type=float),
            "active_released_hard_stop_distance": ParameterValue(active_released_hard_stop_distance, value_type=float),
            "active_release_lateral_offset": ParameterValue(active_release_lateral_offset, value_type=float),
            "active_side_by_side_crawl_throttle": ParameterValue(active_side_by_side_crawl_throttle, value_type=float),
            "active_side_by_side_min_distance": ParameterValue(active_side_by_side_min_distance, value_type=float),
            "opponent_hard_stop_extra_distance": ParameterValue(opponent_hard_stop_extra_distance, value_type=float),
            "active_side_by_side_extra_distance": ParameterValue(active_side_by_side_extra_distance, value_type=float),
            "return_merge_guard_gap": ParameterValue(return_merge_guard_gap, value_type=float),
            "return_merge_guard_distance": ParameterValue(return_merge_guard_distance, value_type=float),
            "return_overlap_crawl_throttle": ParameterValue(return_overlap_crawl_throttle, value_type=float),
            "mpcc_return_overlap_crawl_throttle": ParameterValue(
                mpcc_return_overlap_crawl_throttle,
                value_type=float,
            ),
            "mppi_return_nominal_close_hold_enabled": ParameterValue(
                mppi_return_nominal_close_hold_enabled,
                value_type=bool,
            ),
            "mppi_return_nominal_close_hold_distance": ParameterValue(
                mppi_return_nominal_close_hold_distance,
                value_type=float,
            ),
            "mppi_return_nominal_close_hold_gap": ParameterValue(
                mppi_return_nominal_close_hold_gap,
                value_type=float,
            ),
            "mppi_return_nominal_close_hold_lateral_sep": ParameterValue(
                mppi_return_nominal_close_hold_lateral_sep,
                value_type=float,
            ),
            "mppi_return_nominal_close_hold_min_speed": ParameterValue(
                mppi_return_nominal_close_hold_min_speed,
                value_type=float,
            ),
            "mppi_return_nominal_close_hold_throttle_cap": ParameterValue(
                mppi_return_nominal_close_hold_throttle_cap,
                value_type=float,
            ),
            "mppi_return_brake_guard_crawl_suppress_enabled": ParameterValue(
                mppi_return_brake_guard_crawl_suppress_enabled,
                value_type=bool,
            ),
            "mppi_return_brake_guard_crawl_suppress_distance": ParameterValue(
                mppi_return_brake_guard_crawl_suppress_distance,
                value_type=float,
            ),
            "active_keepout_distance": ParameterValue(active_keepout_distance, value_type=float),
            "active_keepout_lateral_sep": ParameterValue(active_keepout_lateral_sep, value_type=float),
            "active_keepout_throttle_cap": ParameterValue(active_keepout_throttle_cap, value_type=float),
            "mpcc_active_keepout_distance": ParameterValue(mpcc_active_keepout_distance, value_type=float),
            "mpcc_active_keepout_lateral_sep": ParameterValue(mpcc_active_keepout_lateral_sep, value_type=float),
            "active_close_coast_distance": ParameterValue(active_close_coast_distance, value_type=float),
            "active_close_coast_gap": ParameterValue(active_close_coast_gap, value_type=float),
            "active_close_coast_lateral_sep": ParameterValue(active_close_coast_lateral_sep, value_type=float),
            "active_close_coast_throttle_cap": ParameterValue(active_close_coast_throttle_cap, value_type=float),
            "mppi_active_close_coast_distance": ParameterValue(mppi_active_close_coast_distance, value_type=float),
            "mppi_active_close_coast_gap": ParameterValue(mppi_active_close_coast_gap, value_type=float),
            "mppi_pass_close_hold_enabled": ParameterValue(mppi_pass_close_hold_enabled, value_type=bool),
            "mppi_pass_close_hold_gap": ParameterValue(mppi_pass_close_hold_gap, value_type=float),
            "mppi_pass_close_hold_lateral_sep": ParameterValue(mppi_pass_close_hold_lateral_sep, value_type=float),
            "mppi_pass_close_hold_distance": ParameterValue(mppi_pass_close_hold_distance, value_type=float),
            "mppi_pass_close_hold_throttle_cap": ParameterValue(mppi_pass_close_hold_throttle_cap, value_type=float),
            "active_close_lookahead": ParameterValue(active_close_lookahead, value_type=float),
            "active_close_steering_gain": ParameterValue(active_close_steering_gain, value_type=float),
            "wrap_behind_escape_distance": ParameterValue(wrap_behind_escape_distance, value_type=float),
            "wrap_behind_escape_throttle": ParameterValue(wrap_behind_escape_throttle, value_type=float),
            "lateral_setup_min_sep": ParameterValue(lateral_setup_min_sep, value_type=float),
            "lateral_setup_distance": ParameterValue(lateral_setup_distance, value_type=float),
            "lateral_setup_throttle_cap": ParameterValue(lateral_setup_throttle_cap, value_type=float),
            "lateral_setup_lookahead": ParameterValue(lateral_setup_lookahead, value_type=float),
            "lateral_setup_steering_gain": ParameterValue(lateral_setup_steering_gain, value_type=float),
            "prepare_close_throttle_cap": ParameterValue(prepare_close_throttle_cap, value_type=float),
            "prepare_close_distance": ParameterValue(prepare_close_distance, value_type=float),
            "prepare_close_lateral_sep": ParameterValue(prepare_close_lateral_sep, value_type=float),
            "mpcc_prepare_abort_hold_enabled": ParameterValue(mpcc_prepare_abort_hold_enabled, value_type=bool),
            "mpcc_prepare_abort_hold_distance": ParameterValue(mpcc_prepare_abort_hold_distance, value_type=float),
            "mpcc_prepare_abort_hold_lateral_sep": ParameterValue(mpcc_prepare_abort_hold_lateral_sep, value_type=float),
            "mppi_prepare_ramp_time": ParameterValue(mppi_prepare_ramp_time, value_type=float),
            "mppi_prepare_hold_time": ParameterValue(mppi_prepare_hold_time, value_type=float),
            "mppi_prepare_close_throttle_cap": ParameterValue(mppi_prepare_close_throttle_cap, value_type=float),
            "mppi_prepare_close_lateral_sep": ParameterValue(mppi_prepare_close_lateral_sep, value_type=float),
            "mpcc_pass_close_hold_enabled": ParameterValue(mpcc_pass_close_hold_enabled, value_type=bool),
            "mpcc_pass_close_hold_gap": ParameterValue(mpcc_pass_close_hold_gap, value_type=float),
            "mpcc_pass_close_hold_lateral_sep": ParameterValue(mpcc_pass_close_hold_lateral_sep, value_type=float),
            "mpcc_pass_close_hold_distance": ParameterValue(mpcc_pass_close_hold_distance, value_type=float),
            "mpcc_pass_close_hold_throttle_cap": ParameterValue(mpcc_pass_close_hold_throttle_cap, value_type=float),
            "opponent_guard_lookahead": ParameterValue(opponent_guard_lookahead, value_type=float),
            "opponent_guard_steering_gain": ParameterValue(opponent_guard_steering_gain, value_type=float),
            "trailing_follow_throttle": ParameterValue(trailing_follow_throttle, value_type=float),
            "active_min_throttle": ParameterValue(active_min_throttle, value_type=float),
            "passing_safe_min_throttle": ParameterValue(passing_safe_min_throttle, value_type=float),
            "passing_boost_min_distance": ParameterValue(passing_boost_min_distance, value_type=float),
            "boundary_recovery_throttle_scale": ParameterValue(boundary_recovery_throttle_scale, value_type=float),
            "boundary_recovery_offset": ParameterValue(boundary_recovery_offset, value_type=float),
            "boundary_recovery_lookahead": ParameterValue(boundary_recovery_lookahead, value_type=float),
            "boundary_recovery_steering_gain": ParameterValue(boundary_recovery_steering_gain, value_type=float),
            "mpcc_contour_weight": ParameterValue(mpcc_contour_weight, value_type=float),
            "mpcc_lag_weight": ParameterValue(mpcc_lag_weight, value_type=float),
            "mpcc_speed_weight": ParameterValue(mpcc_speed_weight, value_type=float),
            "mpcc_progress_weight": ParameterValue(mpcc_progress_weight, value_type=float),
            "mpcc_control_weight": ParameterValue(mpcc_control_weight, value_type=float),
            "mpcc_control_rate_weight": ParameterValue(mpcc_control_rate_weight, value_type=float),
            "mpcc_obstacle_slack_weight": ParameterValue(mpcc_obstacle_slack_weight, value_type=float),
            "opponent_planning_clearance_margin": ParameterValue(opponent_planning_clearance_margin, value_type=float),
            "mppi_progress_weight": ParameterValue(mppi_progress_weight, value_type=float),
            "mppi_pass_ahead_weight": ParameterValue(mppi_pass_ahead_weight, value_type=float),
            "mppi_close_safety_enabled": ParameterValue(mppi_close_safety_enabled, value_type=bool),
            "mppi_close_safety_distance": ParameterValue(mppi_close_safety_distance, value_type=float),
            "mppi_close_safety_gap": ParameterValue(mppi_close_safety_gap, value_type=float),
            "mppi_close_safety_lateral_sep": ParameterValue(mppi_close_safety_lateral_sep, value_type=float),
            "visualize_rollouts": ParameterValue(visualize_rollouts, value_type=bool),
            "visualize_walls": ParameterValue(visualize_walls, value_type=bool),
            "frame_id": frame_id,
        }],
    )
    monitor_node = Node(
        package="autodrive_roboracer_navigation",
        executable="benchmark_monitor",
        name="benchmark_monitor",
        output="screen",
        parameters=[{
            "planner_type": planner_type,
            "duration_sec": ParameterValue(duration_sec, value_type=float),
            "waypoint_csv": waypoint_csv,
            "collision_distance": ParameterValue(collision_distance, value_type=float),
            "near_miss_distance": ParameterValue(near_miss_distance, value_type=float),
            "results_dir": results_dir,
            "collision_recovery_reset_enabled": ParameterValue(collision_recovery_reset_enabled, value_type=bool),
            "collision_recovery_cooldown_sec": ParameterValue(collision_recovery_cooldown_sec, value_type=float),
            "collision_recovery_stop_sec": ParameterValue(collision_recovery_stop_sec, value_type=float),
            "collision_recovery_wall_ignore_sec": ParameterValue(collision_recovery_wall_ignore_sec, value_type=float),
            "stuck_recovery_reset_enabled": ParameterValue(stuck_recovery_reset_enabled, value_type=bool),
            "stuck_recovery_start_grace_sec": ParameterValue(stuck_recovery_start_grace_sec, value_type=float),
            "stuck_recovery_after_sec": ParameterValue(stuck_recovery_after_sec, value_type=float),
            "stuck_recovery_cooldown_sec": ParameterValue(stuck_recovery_cooldown_sec, value_type=float),
            "stuck_recovery_speed_threshold": ParameterValue(stuck_recovery_speed_threshold, value_type=float),
            "stuck_recovery_progress_epsilon": ParameterValue(stuck_recovery_progress_epsilon, value_type=float),
            "stuck_recovery_min_throttle": ParameterValue(stuck_recovery_min_throttle, value_type=float),
            "boundary_trap_recovery_enabled": ParameterValue(boundary_trap_recovery_enabled, value_type=bool),
            "boundary_trap_recovery_after_sec": ParameterValue(boundary_trap_recovery_after_sec, value_type=float),
            "boundary_trap_recovery_cooldown_sec": ParameterValue(boundary_trap_recovery_cooldown_sec, value_type=float),
            "boundary_trap_speed_threshold": ParameterValue(boundary_trap_speed_threshold, value_type=float),
            "boundary_trap_progress_epsilon": ParameterValue(boundary_trap_progress_epsilon, value_type=float),
            "initial_reset_enabled": ParameterValue(initial_reset_enabled, value_type=bool),
            "initial_reset_pulse_sec": ParameterValue(initial_reset_pulse_sec, value_type=float),
            "initial_reset_repeats": ParameterValue(initial_reset_repeats, value_type=int),
            "initial_reset_between_sec": ParameterValue(initial_reset_between_sec, value_type=float),
            "startup_warmup_enabled": ParameterValue(startup_warmup_enabled, value_type=bool),
            "startup_ready_speed_threshold": ParameterValue(startup_ready_speed_threshold, value_type=float),
            "startup_ready_progress_m": ParameterValue(startup_ready_progress_m, value_type=float),
            "startup_unstick_after_sec": ParameterValue(startup_unstick_after_sec, value_type=float),
            "startup_unstick_cooldown_sec": ParameterValue(startup_unstick_cooldown_sec, value_type=float),
            "startup_warmup_timeout_sec": ParameterValue(startup_warmup_timeout_sec, value_type=float),
            "min_valid_progress_m": ParameterValue(min_valid_progress_m, value_type=float),
            "min_overtake_ego_progress_m": ParameterValue(min_overtake_ego_progress_m, value_type=float),
        }],
    )
    waypoint_visualizer_node = Node(
        package="autodrive_roboracer_navigation",
        executable="waypoint_visualizer",
        name="autodrive_waypoint_visualizer",
        output="screen",
        parameters=[{
            "waypoint_csv": waypoint_csv,
            "frame_id": frame_id,
            "publish_hz": 1.0,
            "marker_scale": 0.07,
        }],
    )
    tf_bridge_node = Node(
        package="autodrive_roboracer_navigation",
        executable="roboracer_tf_bridge",
        name="roboracer_tf_bridge",
        output="screen",
        condition=IfCondition(publish_rviz_tf),
        parameters=[{
            "map_frame": frame_id,
            "base_frame": "roboracer_1",
            "lidar_frame": "lidar",
        }],
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="overtake_benchmark_rviz",
        output="screen",
        condition=IfCondition(rviz),
        arguments=["-d", rviz_config],
    )

    return LaunchDescription([
        DeclareLaunchArgument("planner_type", default_value="mppi"),
        DeclareLaunchArgument("duration_sec", default_value="600.0"),
        DeclareLaunchArgument(
            "waypoint_csv",
            default_value=PathJoinSubstitution([
                FindPackageShare("autodrive_roboracer_navigation"),
                "waypoints",
                "practice_centerline.csv",
            ]),
        ),
        DeclareLaunchArgument("forced_side", default_value="1"),
        DeclareLaunchArgument("ghost_progress_offset_ratio", default_value="0.5"),
        DeclareLaunchArgument("ghost_progress_offset_m", default_value="2.5"),
        DeclareLaunchArgument("ghost_start_s", default_value="-1.0"),
        DeclareLaunchArgument("startup_hold_sec", default_value="1.0"),
        DeclareLaunchArgument("ghost_speed", default_value="0.30"),
        DeclareLaunchArgument("collision_distance", default_value="0.14"),
        DeclareLaunchArgument("near_miss_distance", default_value="0.30"),
        DeclareLaunchArgument("lane_offset", default_value="0.30"),
        DeclareLaunchArgument("pass_clearance", default_value="0.16"),
        DeclareLaunchArgument(
            "inner_wall_csv",
            default_value=PathJoinSubstitution([
                FindPackageShare("autodrive_roboracer_navigation"),
                "maps",
                "practice_inner_wall.csv",
            ]),
        ),
        DeclareLaunchArgument(
            "outer_wall_csv",
            default_value=PathJoinSubstitution([
                FindPackageShare("autodrive_roboracer_navigation"),
                "maps",
                "practice_outer_wall.csv",
            ]),
        ),
        DeclareLaunchArgument("vehicle_half_width", default_value="0.14"),
        DeclareLaunchArgument("wall_safety_margin", default_value="0.005"),
        DeclareLaunchArgument("wall_hard_margin", default_value="0.0"),
        DeclareLaunchArgument("wall_soft_margin", default_value="0.08"),
        DeclareLaunchArgument("boundary_soft_guard_active_only", default_value="true"),
        DeclareLaunchArgument("wall_soft_weight", default_value="20.0"),
        DeclareLaunchArgument("wall_collision_cost", default_value="20000.0"),
        DeclareLaunchArgument("overtake_wall_margin", default_value="0.0"),
        DeclareLaunchArgument("overtake_feasibility_extra_distance", default_value="0.0"),
        DeclareLaunchArgument("overtake_feasibility_step", default_value="0.25"),
        DeclareLaunchArgument("trigger_gap", default_value="4.0"),
        DeclareLaunchArgument("trigger_min_gap", default_value="0.18"),
        DeclareLaunchArgument("pass_abort_gap", default_value="0.24"),
        DeclareLaunchArgument("closing_speed_margin", default_value="0.01"),
        DeclareLaunchArgument("pass_clearance_s", default_value="0.22"),
        DeclareLaunchArgument("return_gap_timeout", default_value="2.5"),
        DeclareLaunchArgument("trailing_prepare_time", default_value="1.0"),
        DeclareLaunchArgument("prepare_ramp_time", default_value="0.5"),
        DeclareLaunchArgument("prepare_hold_time", default_value="0.6"),
        DeclareLaunchArgument("passing_timeout", default_value="6.0"),
        DeclareLaunchArgument("return_ramp_time", default_value="1.0"),
        DeclareLaunchArgument("success_hold_time", default_value="0.8"),
        DeclareLaunchArgument("success_cooldown_time", default_value="1.5"),
        DeclareLaunchArgument("lateral_offset_tolerance", default_value="0.06"),
        DeclareLaunchArgument("opponent_collision_distance", default_value="0.14"),
        DeclareLaunchArgument("opponent_soft_distance", default_value="2.5"),
        DeclareLaunchArgument("opponent_brake_throttle", default_value="-0.25"),
        DeclareLaunchArgument("opponent_brake_min_ratio", default_value="0.25"),
        DeclareLaunchArgument("brake_release_speed", default_value="0.08"),
        DeclareLaunchArgument("allow_reverse", default_value="false"),
        DeclareLaunchArgument("opponent_hard_stop_distance", default_value="0.18"),
        DeclareLaunchArgument("active_opponent_hard_stop_distance", default_value="0.18"),
        DeclareLaunchArgument("active_released_hard_stop_distance", default_value="0.15"),
        DeclareLaunchArgument("active_release_lateral_offset", default_value="0.23"),
        DeclareLaunchArgument("active_side_by_side_crawl_throttle", default_value="0.015"),
        DeclareLaunchArgument("active_side_by_side_min_distance", default_value="0.17"),
        DeclareLaunchArgument("opponent_hard_stop_extra_distance", default_value="0.01"),
        DeclareLaunchArgument("active_side_by_side_extra_distance", default_value="0.01"),
        DeclareLaunchArgument("return_merge_guard_gap", default_value="0.55"),
        DeclareLaunchArgument("return_merge_guard_distance", default_value="0.24"),
        DeclareLaunchArgument("return_overlap_crawl_throttle", default_value="0.025"),
        DeclareLaunchArgument("mpcc_return_overlap_crawl_throttle", default_value="0.0"),
        DeclareLaunchArgument("mppi_return_nominal_close_hold_enabled", default_value="false"),
        DeclareLaunchArgument("mppi_return_nominal_close_hold_distance", default_value="0.22"),
        DeclareLaunchArgument("mppi_return_nominal_close_hold_gap", default_value="0.35"),
        DeclareLaunchArgument("mppi_return_nominal_close_hold_lateral_sep", default_value="0.24"),
        DeclareLaunchArgument("mppi_return_nominal_close_hold_min_speed", default_value="0.10"),
        DeclareLaunchArgument("mppi_return_nominal_close_hold_throttle_cap", default_value="0.0"),
        DeclareLaunchArgument("mppi_return_brake_guard_crawl_suppress_enabled", default_value="false"),
        DeclareLaunchArgument("mppi_return_brake_guard_crawl_suppress_distance", default_value="0.20"),
        DeclareLaunchArgument("active_keepout_distance", default_value="0.0"),
        DeclareLaunchArgument("active_keepout_lateral_sep", default_value="0.45"),
        DeclareLaunchArgument("active_keepout_throttle_cap", default_value="0.0"),
        DeclareLaunchArgument("mpcc_active_keepout_distance", default_value="0.45"),
        DeclareLaunchArgument("mpcc_active_keepout_lateral_sep", default_value="0.50"),
        DeclareLaunchArgument("active_close_coast_distance", default_value="0.65"),
        DeclareLaunchArgument("active_close_coast_gap", default_value="0.75"),
        DeclareLaunchArgument("active_close_coast_lateral_sep", default_value="0.24"),
        DeclareLaunchArgument("active_close_coast_throttle_cap", default_value="0.0"),
        DeclareLaunchArgument("mppi_active_close_coast_distance", default_value="1.15"),
        DeclareLaunchArgument("mppi_active_close_coast_gap", default_value="1.0"),
        DeclareLaunchArgument("mppi_pass_close_hold_enabled", default_value="true"),
        DeclareLaunchArgument("mppi_pass_close_hold_gap", default_value="0.35"),
        DeclareLaunchArgument("mppi_pass_close_hold_lateral_sep", default_value="0.38"),
        DeclareLaunchArgument("mppi_pass_close_hold_distance", default_value="0.65"),
        DeclareLaunchArgument("mppi_pass_close_hold_throttle_cap", default_value="0.0"),
        DeclareLaunchArgument("active_close_lookahead", default_value="0.65"),
        DeclareLaunchArgument("active_close_steering_gain", default_value="1.4"),
        DeclareLaunchArgument("wrap_behind_escape_distance", default_value="0.75"),
        DeclareLaunchArgument("wrap_behind_escape_throttle", default_value="0.18"),
        DeclareLaunchArgument("lateral_setup_min_sep", default_value="0.17"),
        DeclareLaunchArgument("lateral_setup_distance", default_value="0.55"),
        DeclareLaunchArgument("lateral_setup_throttle_cap", default_value="0.0"),
        DeclareLaunchArgument("lateral_setup_lookahead", default_value="1.2"),
        DeclareLaunchArgument("lateral_setup_steering_gain", default_value="1.0"),
        DeclareLaunchArgument("prepare_close_throttle_cap", default_value="0.04"),
        DeclareLaunchArgument("prepare_close_distance", default_value="1.10"),
        DeclareLaunchArgument("prepare_close_lateral_sep", default_value="0.16"),
        DeclareLaunchArgument("mpcc_prepare_abort_hold_enabled", default_value="false"),
        DeclareLaunchArgument("mpcc_prepare_abort_hold_distance", default_value="0.65"),
        DeclareLaunchArgument("mpcc_prepare_abort_hold_lateral_sep", default_value="0.45"),
        DeclareLaunchArgument("mppi_prepare_ramp_time", default_value="0.5"),
        DeclareLaunchArgument("mppi_prepare_hold_time", default_value="0.6"),
        DeclareLaunchArgument("mppi_prepare_close_throttle_cap", default_value="0.04"),
        DeclareLaunchArgument("mppi_prepare_close_lateral_sep", default_value="0.16"),
        DeclareLaunchArgument("mpcc_pass_close_hold_enabled", default_value="false"),
        DeclareLaunchArgument("mpcc_pass_close_hold_gap", default_value="0.55"),
        DeclareLaunchArgument("mpcc_pass_close_hold_lateral_sep", default_value="0.42"),
        DeclareLaunchArgument("mpcc_pass_close_hold_distance", default_value="0.65"),
        DeclareLaunchArgument("mpcc_pass_close_hold_throttle_cap", default_value="0.0"),
        DeclareLaunchArgument("opponent_guard_lookahead", default_value="1.2"),
        DeclareLaunchArgument("opponent_guard_steering_gain", default_value="1.0"),
        DeclareLaunchArgument("trailing_follow_throttle", default_value="0.045"),
        DeclareLaunchArgument("active_min_throttle", default_value="0.025"),
        DeclareLaunchArgument("passing_safe_min_throttle", default_value="0.0"),
        DeclareLaunchArgument("passing_boost_min_distance", default_value="0.28"),
        DeclareLaunchArgument("boundary_recovery_throttle_scale", default_value="0.35"),
        DeclareLaunchArgument("boundary_recovery_offset", default_value="0.18"),
        DeclareLaunchArgument("boundary_recovery_lookahead", default_value="0.65"),
        DeclareLaunchArgument("boundary_recovery_steering_gain", default_value="1.4"),
        DeclareLaunchArgument("mpcc_contour_weight", default_value="5.0"),
        DeclareLaunchArgument("mpcc_lag_weight", default_value="0.8"),
        DeclareLaunchArgument("mpcc_speed_weight", default_value="0.4"),
        DeclareLaunchArgument("mpcc_progress_weight", default_value="0.7"),
        DeclareLaunchArgument("mpcc_control_weight", default_value="0.08"),
        DeclareLaunchArgument("mpcc_control_rate_weight", default_value="0.18"),
        DeclareLaunchArgument("mpcc_obstacle_slack_weight", default_value="80.0"),
        DeclareLaunchArgument("opponent_planning_clearance_margin", default_value="0.005"),
        DeclareLaunchArgument("mppi_progress_weight", default_value="0.45"),
        DeclareLaunchArgument("mppi_pass_ahead_weight", default_value="0.35"),
        DeclareLaunchArgument("mppi_close_safety_enabled", default_value="false"),
        DeclareLaunchArgument("mppi_close_safety_distance", default_value="0.75"),
        DeclareLaunchArgument("mppi_close_safety_gap", default_value="1.0"),
        DeclareLaunchArgument("mppi_close_safety_lateral_sep", default_value="0.32"),
        DeclareLaunchArgument("target_throttle", default_value="0.04"),
        DeclareLaunchArgument("min_throttle", default_value="0.0"),
        DeclareLaunchArgument("max_throttle", default_value="0.08"),
        DeclareLaunchArgument("normal_target_throttle", default_value="0.12"),
        DeclareLaunchArgument("normal_min_throttle", default_value="0.08"),
        DeclareLaunchArgument("normal_max_throttle", default_value="0.45"),
        DeclareLaunchArgument("normal_low_speed_throttle_floor", default_value="0.12"),
        DeclareLaunchArgument("normal_low_speed_floor_speed", default_value="0.25"),
        DeclareLaunchArgument("lookahead_distance", default_value="1.2"),
        DeclareLaunchArgument("steering_gain", default_value="1.0"),
        DeclareLaunchArgument("curvature_slowdown_gain", default_value="2.0"),
        DeclareLaunchArgument("results_dir", default_value="results/overtake_benchmark"),
        DeclareLaunchArgument("collision_recovery_reset_enabled", default_value="true"),
        DeclareLaunchArgument("collision_recovery_cooldown_sec", default_value="3.0"),
        DeclareLaunchArgument("collision_recovery_stop_sec", default_value="0.35"),
        DeclareLaunchArgument("collision_recovery_wall_ignore_sec", default_value="2.0"),
        DeclareLaunchArgument("stuck_recovery_reset_enabled", default_value="true"),
        DeclareLaunchArgument("stuck_recovery_start_grace_sec", default_value="8.0"),
        DeclareLaunchArgument("stuck_recovery_after_sec", default_value="5.0"),
        DeclareLaunchArgument("stuck_recovery_cooldown_sec", default_value="8.0"),
        DeclareLaunchArgument("stuck_recovery_speed_threshold", default_value="0.03"),
        DeclareLaunchArgument("stuck_recovery_progress_epsilon", default_value="0.02"),
        DeclareLaunchArgument("stuck_recovery_min_throttle", default_value="0.04"),
        DeclareLaunchArgument("boundary_trap_recovery_enabled", default_value="true"),
        DeclareLaunchArgument("boundary_trap_recovery_after_sec", default_value="3.0"),
        DeclareLaunchArgument("boundary_trap_recovery_cooldown_sec", default_value="8.0"),
        DeclareLaunchArgument("boundary_trap_speed_threshold", default_value="0.03"),
        DeclareLaunchArgument("boundary_trap_progress_epsilon", default_value="0.02"),
        DeclareLaunchArgument("initial_reset_enabled", default_value="true"),
        DeclareLaunchArgument("initial_reset_pulse_sec", default_value="0.2"),
        DeclareLaunchArgument("initial_reset_repeats", default_value="1"),
        DeclareLaunchArgument("initial_reset_between_sec", default_value="0.2"),
        DeclareLaunchArgument("startup_warmup_enabled", default_value="true"),
        DeclareLaunchArgument("startup_ready_speed_threshold", default_value="0.10"),
        DeclareLaunchArgument("startup_ready_progress_m", default_value="0.20"),
        DeclareLaunchArgument("startup_unstick_after_sec", default_value="4.0"),
        DeclareLaunchArgument("startup_unstick_cooldown_sec", default_value="4.0"),
        DeclareLaunchArgument("startup_warmup_timeout_sec", default_value="30.0"),
        DeclareLaunchArgument("min_valid_progress_m", default_value="1.0"),
        DeclareLaunchArgument("min_overtake_ego_progress_m", default_value="0.5"),
        DeclareLaunchArgument("visualize_rollouts", default_value="true"),
        DeclareLaunchArgument("visualize_walls", default_value="false"),
        DeclareLaunchArgument("frame_id", default_value="map"),
        DeclareLaunchArgument("publish_rviz_tf", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=PathJoinSubstitution([
                FindPackageShare("autodrive_roboracer_navigation"),
                "rviz",
                "overtake_benchmark.rviz",
            ]),
        ),
        ghost_node,
        controller_node,
        monitor_node,
        waypoint_visualizer_node,
        tf_bridge_node,
        rviz_node,
        RegisterEventHandler(
            OnProcessExit(
                target_action=monitor_node,
                on_exit=[
                    EmitEvent(
                        event=Shutdown(reason="benchmark duration elapsed")
                    )
                ],
            )
        ),
    ])
