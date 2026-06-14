from autodrive_roboracer_navigation.benchmark_monitor import BenchmarkMonitor
from autodrive_roboracer_navigation.overtake_common import TrackModel, VehicleState
from autodrive_roboracer_navigation.waypoint_io import load_waypoints


WAYPOINT_CSV = "waypoints/practice_centerline.csv"


def make_monitor_stub():
    monitor = object.__new__(BenchmarkMonitor)
    monitor.track = TrackModel(load_waypoints(WAYPOINT_CSV))
    monitor.pass_candidate = False
    monitor.pass_clear_since = None
    monitor.pass_progress_start = None
    monitor.pass_had_collision = False
    monitor.progress_accum = 0.0
    monitor.min_overtake_ego_progress_m = 0.5
    monitor.overtake_hold_sec = 1.0
    monitor.overtakes = 0
    return monitor


def state_at(track, progress):
    pose = track.sample(progress)
    return VehicleState(pose.x, pose.y, pose.yaw, speed=0.0, progress=progress, stamp=0.0)


def test_overtake_not_counted_when_ego_does_not_progress():
    monitor = make_monitor_stub()
    track = monitor.track
    ego = state_at(track, 0.0)
    opponent_ahead = state_at(track, 2.0)
    opponent_wrapped_behind = state_at(track, track.total_length - 2.0)

    monitor.update_overtake_detection(0.0, ego, opponent_ahead, collision_now=False)
    monitor.update_overtake_detection(2.0, ego, opponent_wrapped_behind, collision_now=False)
    monitor.update_overtake_detection(3.1, ego, opponent_wrapped_behind, collision_now=False)

    assert monitor.overtakes == 0


def test_overtake_counted_after_ego_progresses_enough():
    monitor = make_monitor_stub()
    track = monitor.track
    ego = state_at(track, 0.0)
    opponent_ahead = state_at(track, 2.0)
    opponent_behind = state_at(track, track.total_length - 2.0)

    monitor.update_overtake_detection(0.0, ego, opponent_ahead, collision_now=False)
    monitor.progress_accum = 0.6
    monitor.update_overtake_detection(2.0, ego, opponent_behind, collision_now=False)
    monitor.update_overtake_detection(3.1, ego, opponent_behind, collision_now=False)

    assert monitor.overtakes == 1


def test_benchmark_validity_requires_samples_and_progress():
    monitor = object.__new__(BenchmarkMonitor)
    monitor.samples = []
    monitor.progress_accum = 0.0
    monitor.min_valid_progress_m = 1.0
    assert monitor.validity() == (False, "missing_ego_or_opponent_samples")

    monitor.samples = [{"time_sec": 0.0}]
    assert monitor.validity() == (False, "ego_progress_below_min")

    monitor.progress_accum = 1.1
    assert monitor.validity() == (True, "")


def test_boundary_trap_recovery_counts_hard_zero_throttle_stop():
    monitor = object.__new__(BenchmarkMonitor)
    monitor.collision_recovery_reset_enabled = True
    monitor.boundary_trap_recovery_enabled = True
    monitor.start_wall = 0.0
    monitor.stuck_recovery_start_grace_sec = 1.0
    monitor.last_recovery_reset_time = -100.0
    monitor.last_boundary_trap_recovery_time = -100.0
    monitor.boundary_trap_recovery_cooldown_sec = 8.0
    monitor.boundary_trap_speed_threshold = 0.03
    monitor.boundary_trap_progress_epsilon = 0.02
    monitor.boundary_trap_recovery_after_sec = 3.0
    monitor.last_progress_delta = 0.0
    monitor.last_throttle = 0.0
    monitor.boundary_trap_since = None
    monitor.boundary_trap_recovery_resets = 0
    monitor.publish_recovery_reset = lambda now: True

    ego = VehicleState(0.0, 0.0, 0.0, speed=0.0, progress=0.0, stamp=0.0)
    status = {"boundary_reject": "hard"}

    monitor.update_boundary_trap_recovery(2.0, ego, status, collision_now=False)
    assert monitor.boundary_trap_recovery_resets == 0

    monitor.update_boundary_trap_recovery(5.1, ego, status, collision_now=False)
    assert monitor.boundary_trap_recovery_resets == 1
