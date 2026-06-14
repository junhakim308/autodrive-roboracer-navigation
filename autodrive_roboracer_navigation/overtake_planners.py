#!/usr/bin/env python3

import math
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from .overtake_common import (
    OpponentPrediction,
    OvertakeDecision,
    PlannerConfig,
    TrackModel,
    VehicleState,
    clamp,
    corridor_points,
    path_clearance_cost,
    pure_pursuit_command,
)

try:
    import casadi as ca
except Exception:  # pragma: no cover - depends on local optional install
    ca = None


@dataclass
class PlannerResult:
    throttle: float
    steering: float
    solve_time_ms: float
    mode: str
    used_fallback: bool = False
    debug_rollouts: Optional[List[Tuple[float, np.ndarray, np.ndarray]]] = None
    best_rollout: Optional[Tuple[np.ndarray, np.ndarray]] = None


class BasePlanner:
    name = "base"

    def __init__(self, track: TrackModel, config: PlannerConfig):
        self.track = track
        self.config = config
        self.last_command = np.asarray([config.target_throttle, 0.0], dtype=float)

    def plan(self, ego: VehicleState, opponent: VehicleState, prediction: OpponentPrediction, decision: OvertakeDecision) -> PlannerResult:
        raise NotImplementedError

    def fallback(self, ego: VehicleState, prediction: OpponentPrediction, decision: OvertakeDecision, mode: str) -> PlannerResult:
        start = time.perf_counter()
        speed_scale = 0.8 if path_clearance_cost([ego.x], [ego.y], prediction, self.config.pass_clearance) > 0.0 else 1.0
        throttle, steering = pure_pursuit_command(self.track, ego, decision.desired_offset, self.config, speed_scale=speed_scale)
        self.last_command = np.asarray([throttle, steering], dtype=float)
        return PlannerResult(throttle, steering, (time.perf_counter() - start) * 1000.0, mode, used_fallback=True)

    @property
    def opponent_planning_clearance(self) -> float:
        return max(
            self.config.pass_clearance,
            self.config.opponent_collision_distance + self.config.opponent_planning_clearance_margin,
        )


class MPPIPlanner(BasePlanner):
    name = "mppi"

    def __init__(self, track: TrackModel, config: PlannerConfig):
        super().__init__(track, config)
        self.rng = np.random.default_rng(7)
        self.samples = 96
        self.noise = np.asarray([0.08, 0.35], dtype=float)

    def _rollout(self, ego: VehicleState, commands: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        n = commands.shape[0]
        xs = np.zeros(n + 1, dtype=float)
        ys = np.zeros(n + 1, dtype=float)
        yaws = np.zeros(n + 1, dtype=float)
        speeds = np.zeros(n + 1, dtype=float)
        xs[0], ys[0], yaws[0] = ego.x, ego.y, ego.yaw
        speeds[0] = max(ego.speed, 0.2)
        for i, (throttle, steering) in enumerate(commands):
            speed = clamp(0.75 + 3.0 * throttle, 0.0, 2.4)
            steering_angle = steering * self.config.steering_angle_at_command_one
            yaws[i + 1] = yaws[i] + speed / self.config.wheelbase * math.tan(steering_angle) * self.config.dt
            xs[i + 1] = xs[i] + speed * math.cos(yaws[i + 1]) * self.config.dt
            ys[i + 1] = ys[i] + speed * math.sin(yaws[i + 1]) * self.config.dt
            speeds[i + 1] = speed
        return xs, ys, yaws

    def _score(self, xs: np.ndarray, ys: np.ndarray, commands: np.ndarray, ego: VehicleState, prediction: OpponentPrediction, offset: float) -> float:
        cost = 0.0
        corridor = corridor_points(self.track, ego.progress, max(ego.speed, 0.6), self.config.dt, len(commands), offset)
        for i in range(1, len(xs)):
            c = corridor[min(i, len(corridor) - 1)]
            track_error = math.hypot(xs[i] - c.x, ys[i] - c.y)
            cost += 2.4 * track_error * track_error
            center = self.track.project(float(xs[i]), float(ys[i]))
            ego_progress_delta = self.track.forward_delta(ego.progress, center.s)
            cost -= self.config.mppi_progress_weight * ego_progress_delta
            lateral = abs(self.track.lateral_error(float(xs[i]), float(ys[i]), center.s))
            cost += 0.4 * max(0.0, lateral - abs(offset) - 0.35) ** 2
            if i < len(prediction.x):
                clearance = math.hypot(xs[i] - prediction.x[i], ys[i] - prediction.y[i])
                planning_clearance = self.opponent_planning_clearance
                cost += 40.0 * max(0.0, planning_clearance - clearance) ** 2
                opponent_progress_delta = self.track.forward_delta(ego.progress, float(prediction.s[i]))
                pass_deficit = max(
                    0.0,
                    opponent_progress_delta + self.config.pass_clearance_s - ego_progress_delta,
                )
                cost += self.config.mppi_pass_ahead_weight * pass_deficit * pass_deficit
        cost += 0.4 * float(np.sum(np.diff(commands[:, 1], prepend=self.last_command[1]) ** 2))
        cost += 0.2 * float(np.sum(np.diff(commands[:, 0], prepend=self.last_command[0]) ** 2))
        return float(cost)

    def _has_boundary_violation(self, xs: np.ndarray, ys: np.ndarray) -> bool:
        if not self.track.has_boundaries:
            return False
        for x, y in zip(xs[1:], ys[1:]):
            if self.track.wall_margin(float(x), float(y), self.config).margin < 0.0:
                return True
        return False

    def plan(self, ego: VehicleState, opponent: VehicleState, prediction: OpponentPrediction, decision: OvertakeDecision) -> PlannerResult:
        start = time.perf_counter()
        nominal_throttle, nominal_steering = pure_pursuit_command(self.track, ego, decision.desired_offset, self.config)
        nominal = np.tile(np.asarray([nominal_throttle, nominal_steering], dtype=float), (self.config.horizon_steps, 1))
        best_cost = float("inf")
        best = nominal
        best_rollout = None
        debug_rollouts = []
        for _ in range(self.samples):
            commands = nominal + self.rng.normal(0.0, self.noise, size=nominal.shape)
            commands[:, 0] = np.clip(commands[:, 0], self.config.min_throttle, self.config.max_throttle)
            commands[:, 1] = np.clip(commands[:, 1], -self.config.max_steering, self.config.max_steering)
            xs, ys, _ = self._rollout(ego, commands)
            boundary_violation = self._has_boundary_violation(xs, ys)
            cost = 1e9 if boundary_violation else self._score(xs, ys, commands, ego, prediction, decision.desired_offset)
            debug_rollouts.append((cost, xs, ys))
            if not boundary_violation and cost < best_cost:
                best_cost = cost
                best = commands
                best_rollout = (xs, ys)
        if best_rollout is None:
            throttle, steering = pure_pursuit_command(self.track, ego, 0.0, self.config, speed_scale=0.55)
            self.last_command = np.asarray([throttle, steering], dtype=float)
            debug_rollouts.sort(key=lambda item: item[0])
            return PlannerResult(
                throttle,
                steering,
                (time.perf_counter() - start) * 1000.0,
                f"{self.name}_boundary_reject",
                used_fallback=True,
                debug_rollouts=debug_rollouts[:48],
                best_rollout=None,
            )
        throttle, steering = float(best[0, 0]), float(best[0, 1])
        self.last_command = np.asarray([throttle, steering], dtype=float)
        debug_rollouts.sort(key=lambda item: item[0])
        return PlannerResult(
            throttle,
            steering,
            (time.perf_counter() - start) * 1000.0,
            self.name,
            debug_rollouts=debug_rollouts[:48],
            best_rollout=best_rollout,
        )


class CasadiPlanner(BasePlanner):
    name = "casadi"
    safety_weight = 25.0
    contour_weight = 4.0
    lag_weight = 0.4
    speed_weight = 0.2
    progress_weight = 0.0
    control_weight = 0.08
    control_rate_weight = 0.2
    obstacle_slack_weight = 45.0

    def _cost_weights(self) -> Tuple[float, float, float, float, float, float, float]:
        if self.name == "mpcc":
            return (
                self.config.mpcc_contour_weight,
                self.config.mpcc_lag_weight,
                self.config.mpcc_speed_weight,
                self.config.mpcc_progress_weight,
                self.config.mpcc_control_weight,
                self.config.mpcc_control_rate_weight,
                self.config.mpcc_obstacle_slack_weight,
            )
        return (
            self.contour_weight,
            self.lag_weight,
            self.speed_weight,
            self.progress_weight,
            self.control_weight,
            self.control_rate_weight,
            self.obstacle_slack_weight,
        )

    def _solve_casadi(self, ego: VehicleState, prediction: OpponentPrediction, offset: float, hard_safety: bool) -> Optional[Tuple[float, float]]:
        if ca is None:
            return None
        n = min(self.config.horizon_steps, 12)
        dt = self.config.dt
        (
            q_contour,
            q_lag,
            q_speed,
            q_progress,
            r_u,
            r_du,
            q_obstacle,
        ) = self._cost_weights()
        opti = ca.Opti()
        x = opti.variable(n + 1)
        y = opti.variable(n + 1)
        yaw = opti.variable(n + 1)
        throttle = opti.variable(n)
        steering = opti.variable(n)
        opti.subject_to(x[0] == ego.x)
        opti.subject_to(y[0] == ego.y)
        opti.subject_to(yaw[0] == ego.yaw)
        objective = 0
        corridor = corridor_points(self.track, ego.progress, max(ego.speed, 0.7), dt, n, offset)
        target_speed = 0.75 + 3.0 * self.config.target_throttle
        for i in range(n):
            speed = 0.75 + 3.0 * throttle[i]
            steer_angle = steering[i] * self.config.steering_angle_at_command_one
            opti.subject_to(x[i + 1] == x[i] + speed * ca.cos(yaw[i]) * dt)
            opti.subject_to(y[i + 1] == y[i] + speed * ca.sin(yaw[i]) * dt)
            opti.subject_to(yaw[i + 1] == yaw[i] + speed / self.config.wheelbase * ca.tan(steer_angle) * dt)
            opti.subject_to(opti.bounded(self.config.min_throttle, throttle[i], self.config.max_throttle))
            opti.subject_to(opti.bounded(-self.config.max_steering, steering[i], self.config.max_steering))
            objective += q_speed * (speed - target_speed) ** 2
            objective += r_u * (throttle[i] ** 2 + steering[i] ** 2)
            if i == 0:
                objective += r_du * ((throttle[i] - self.last_command[0]) ** 2 + (steering[i] - self.last_command[1]) ** 2)
            else:
                objective += r_du * ((throttle[i] - throttle[i - 1]) ** 2 + (steering[i] - steering[i - 1]) ** 2)
            ref = corridor[i]
            progress_step = math.cos(ref.yaw) * (x[i + 1] - x[i]) + math.sin(ref.yaw) * (y[i + 1] - y[i])
            objective -= q_progress * progress_step
        for i in range(1, n + 1):
            ref = corridor[i]
            dx_ref = x[i] - ref.x
            dy_ref = y[i] - ref.y
            contour_error = -math.sin(ref.yaw) * dx_ref + math.cos(ref.yaw) * dy_ref
            lag_error = math.cos(ref.yaw) * dx_ref + math.sin(ref.yaw) * dy_ref
            objective += q_contour * contour_error ** 2 + q_lag * lag_error ** 2
            if i < len(prediction.x):
                dx = x[i] - float(prediction.x[i])
                dy = y[i] - float(prediction.y[i])
                dist2 = dx * dx + dy * dy
                planning_clearance = self.opponent_planning_clearance
                if hard_safety:
                    opti.subject_to(dist2 >= planning_clearance ** 2)
                obstacle_slack = opti.variable()
                opti.subject_to(obstacle_slack >= 0.0)
                opti.subject_to(obstacle_slack >= planning_clearance ** 2 - dist2)
                objective += q_obstacle * obstacle_slack ** 2
            if self.track.has_boundaries:
                center_ref = self.track.sample(ref.s, offset=0.0)
                dx_center = x[i] - center_ref.x
                dy_center = y[i] - center_ref.y
                lateral_from_center = -math.sin(center_ref.yaw) * dx_center + math.cos(center_ref.yaw) * dy_center
                left_limit = self.track.usable_side_offset(ref.s, 1, self.config)
                right_limit = self.track.usable_side_offset(ref.s, -1, self.config)
                opti.subject_to(lateral_from_center <= left_limit)
                opti.subject_to(lateral_from_center >= -right_limit)
        opti.minimize(objective)
        for i, ref in enumerate(corridor):
            opti.set_initial(x[i], ref.x)
            opti.set_initial(y[i], ref.y)
            opti.set_initial(yaw[i], ref.yaw)
        opti.set_initial(throttle, self.last_command[0])
        opti.set_initial(steering, self.last_command[1])
        opts = {"print_time": False, "ipopt": {"print_level": 0, "max_iter": 70, "tol": 1e-3}}
        opti.solver("ipopt", opts)
        try:
            sol = opti.solve()
        except Exception:
            return None
        return float(sol.value(throttle[0])), float(sol.value(steering[0]))

    def plan(self, ego: VehicleState, opponent: VehicleState, prediction: OpponentPrediction, decision: OvertakeDecision) -> PlannerResult:
        start = time.perf_counter()
        command = self._solve_casadi(ego, prediction, decision.desired_offset, hard_safety=False)
        if command is None:
            return self.fallback(ego, prediction, decision, self.name)
        throttle = clamp(command[0], self.config.min_throttle, self.config.max_throttle)
        steering = clamp(command[1], -self.config.max_steering, self.config.max_steering)
        self.last_command = np.asarray([throttle, steering], dtype=float)
        return PlannerResult(throttle, steering, (time.perf_counter() - start) * 1000.0, self.name)


class MPCCPlanner(CasadiPlanner):
    name = "mpcc"
    safety_weight = 18.0
    contour_weight = 3.5


class OBCAPlanner(CasadiPlanner):
    name = "obca"
    safety_weight = 35.0
    contour_weight = 4.8

    def plan(self, ego: VehicleState, opponent: VehicleState, prediction: OpponentPrediction, decision: OvertakeDecision) -> PlannerResult:
        start = time.perf_counter()
        command = self._solve_casadi(ego, prediction, decision.desired_offset, hard_safety=True)
        if command is None:
            return self.fallback(ego, prediction, decision, self.name)
        throttle = clamp(command[0], self.config.min_throttle, self.config.max_throttle)
        steering = clamp(command[1], -self.config.max_steering, self.config.max_steering)
        self.last_command = np.asarray([throttle, steering], dtype=float)
        return PlannerResult(throttle, steering, (time.perf_counter() - start) * 1000.0, self.name)


def make_planner(name: str, track: TrackModel, config: PlannerConfig) -> BasePlanner:
    normalized = name.strip().lower()
    if normalized == "mppi":
        return MPPIPlanner(track, config)
    if normalized == "mpcc":
        return MPCCPlanner(track, config)
    if normalized == "obca":
        return OBCAPlanner(track, config)
    raise ValueError(f"Unknown planner_type '{name}'. Expected mppi, mpcc, or obca.")
