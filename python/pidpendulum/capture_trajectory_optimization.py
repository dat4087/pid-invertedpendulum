"""Offline direct-shooting design for predictive capture trajectories.

This command is intentionally non-real-time. It searches a bounded sequence of
100 ms duty targets, simulates the 5 ms output slew and candidate plant, and
scores the best reachable LQR-admission state anywhere along the trajectory.
The generated sequence is design evidence for a compact feedback policy; it is
not a command file and cannot authorize Blue motor output.
"""

from __future__ import annotations

import argparse
import collections
import dataclasses
import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import differential_evolution

from pidpendulum.capture_model_validation import load_telemetry
from pidpendulum.contracts import Action, BridgeMode
from pidpendulum.predictive_capture import PredictiveCaptureOptimizer
from pidpendulum.simulator.mechanics import PlantState, ReducedFurutaPlant
from pidpendulum.simulator.motor import CharacterizedMotor, MotorParameters


@dataclasses.dataclass(frozen=True)
class CaptureTrajectoryOptimizationConfig:
    """Search duration, actuator bounds, reach-set scales, and solver budget."""

    segment_count: int = 15
    segment_duration_s: float = 0.10
    control_period_s: float = 0.005
    maximum_duty: float = 0.20
    maximum_duty_rate_per_s: float = 20.0
    capture_angle_rad: float = math.radians(12.0)
    capture_pendulum_rate_rad_s: float = 1.5
    capture_arm_rate_rad_s: float = 1.0
    capture_dwell_ticks: int = 3
    angle_weight: float = 12.0
    pendulum_rate_weight: float = 8.0
    arm_rate_weight: float = 3.0
    duty_weight: float = 0.20
    duty_change_weight: float = 0.05
    population_size: int = 5
    maximum_iterations: int = 35
    random_seed: int = 4087

    def validate(self):
        """Reject unbounded, nonintegral, or nonphysical optimization inputs."""
        positive = (
            self.segment_duration_s,
            self.control_period_s,
            self.maximum_duty,
            self.maximum_duty_rate_per_s,
            self.capture_angle_rad,
            self.capture_pendulum_rate_rad_s,
            self.capture_arm_rate_rad_s,
        )
        weights = (
            self.angle_weight,
            self.pendulum_rate_weight,
            self.arm_rate_weight,
            self.duty_weight,
            self.duty_change_weight,
        )
        if (
            self.segment_count < 1
            or self.population_size < 1
            or self.capture_dwell_ticks < 1
        ):
            raise ValueError("positive segment and population counts are required")
        if self.maximum_iterations < 0:
            raise ValueError("maximum iterations must be nonnegative")
        if any(not math.isfinite(value) or value <= 0.0 for value in positive):
            raise ValueError(
                "trajectory timing, limits, and capture scales must be positive"
            )
        if self.maximum_duty > 1.0 or self.capture_angle_rad >= math.pi:
            raise ValueError("duty and capture angle exceed normalized bounds")
        if any(not math.isfinite(value) or value < 0.0 for value in weights):
            raise ValueError("trajectory cost weights must be nonnegative")
        ratio = self.segment_duration_s / self.control_period_s
        if not math.isclose(ratio, round(ratio), abs_tol=1e-12):
            raise ValueError("segment duration must contain exact control periods")


@dataclasses.dataclass(frozen=True)
class CaptureTrajectoryOptimizationResult:
    """Deterministic solver output and its best predicted admission state."""

    target_duties: tuple[float, ...]
    objective: float
    solver_success: bool
    solver_evaluations: int
    best_time_s: float
    best_state: PlantState
    reaches_capture_box: bool


@dataclasses.dataclass(frozen=True)
class CaptureTrajectoryEnsembleResult:
    """One common target sequence and each uncertainty member's outcome."""

    target_duties: tuple[float, ...]
    worst_objective: float
    solver_success: bool
    solver_evaluations: int
    member_results: tuple[CaptureTrajectoryOptimizationResult, ...]


class CaptureTrajectoryOptimizer:
    """Optimize slew-limited duty targets against one measured initial state."""

    def __init__(self, config=None, plant_parameters=None):
        self.config = config or CaptureTrajectoryOptimizationConfig()
        self.config.validate()
        candidate = PredictiveCaptureOptimizer()
        self.plant_parameters = plant_parameters or candidate.plant_parameters

    @staticmethod
    def _upright_error(angle_rad):
        """Return shortest signed pendulum error from upright."""
        return math.atan2(math.sin(angle_rad - math.pi), math.cos(angle_rad - math.pi))

    def _reach_score(self, state):
        """Return normalized squared distance to the conservative handoff set."""
        c = self.config
        return (
            c.angle_weight
            * (self._upright_error(state.pendulum_position_rad) / c.capture_angle_rad)
            ** 2
            + c.pendulum_rate_weight
            * (state.pendulum_velocity_rad_s / c.capture_pendulum_rate_rad_s) ** 2
            + c.arm_rate_weight
            * (state.arm_velocity_rad_s / c.capture_arm_rate_rad_s) ** 2
        )

    def _inside_capture_box(self, state):
        """Apply the candidate controller's three terminal admission bounds."""
        c = self.config
        return (
            abs(self._upright_error(state.pendulum_position_rad)) <= c.capture_angle_rad
            and abs(state.pendulum_velocity_rad_s) <= c.capture_pendulum_rate_rad_s
            and abs(state.arm_velocity_rad_s) <= c.capture_arm_rate_rad_s
        )

    def _capture_violation(self, state):
        """Return squared normalized excess beyond the hard admission bounds."""
        c = self.config
        normalized = (
            abs(self._upright_error(state.pendulum_position_rad)) / c.capture_angle_rad,
            abs(state.pendulum_velocity_rad_s) / c.capture_pendulum_rate_rad_s,
            abs(state.arm_velocity_rad_s) / c.capture_arm_rate_rad_s,
        )
        return sum(max(0.0, value - 1.0) ** 2 for value in normalized)

    def rollout(self, initial_state, battery_voltage_v, targets):
        """Return objective and best state from one slew-limited target sequence."""
        if len(targets) != self.config.segment_count:
            raise ValueError("target count must match configured segment count")
        plant = ReducedFurutaPlant(self.plant_parameters, initial_state)
        motor = CharacterizedMotor(
            electrical_parameters=dataclasses.replace(
                MotorParameters(), bus_voltage_v=battery_voltage_v
            )
        )
        duty = 0.0
        maximum_change = (
            self.config.maximum_duty_rate_per_s * self.config.control_period_s
        )
        ticks_per_segment = round(
            self.config.segment_duration_s / self.config.control_period_s
        )
        best_objective = math.inf
        best_time_s = 0.0
        best_state = initial_state
        reaches_capture_box = False
        dwell_window = collections.deque(maxlen=self.config.capture_dwell_ticks)
        tick = 0
        for target in targets:
            for _ in range(ticks_per_segment):
                duty = max(duty - maximum_change, min(duty + maximum_change, target))
                action = Action(bridge_mode=BridgeMode.DRIVE, duty=float(duty))
                plant.step_rk4(
                    self.config.control_period_s,
                    lambda velocity, selected=action: (
                        motor.evaluate(selected, velocity).arm_torque_n_m
                    ),
                )
                tick += 1
                dwell_window.append(plant.state)
                if len(dwell_window) == self.config.capture_dwell_ticks:
                    # Minimize the worst release in the dwell window so a
                    # single favorable crossing cannot masquerade as capture.
                    score = max(self._reach_score(state) for state in dwell_window)
                    violation = max(
                        self._capture_violation(state) for state in dwell_window
                    )
                    window_inside = violation <= 1e-15
                    reaches_capture_box = reaches_capture_box or window_inside
                    # A hard-set miss must never beat an admissible but
                    # noncentral release. Within either class, retain the
                    # original smooth reach score for useful search guidance.
                    objective = 10_000.0 * violation + score
                    if objective < best_objective:
                        best_objective = objective
                        best_time_s = tick * self.config.control_period_s
                        best_state = plant.state
        target_array = np.asarray(targets, dtype=float)
        activity = self.config.duty_weight * float(np.mean(target_array**2))
        changes = self.config.duty_change_weight * float(
            np.sum(np.diff(target_array) ** 2)
        )
        return (
            best_objective + activity + changes,
            best_time_s,
            best_state,
            reaches_capture_box,
        )

    def optimize(self, initial_state, battery_voltage_v):
        """Run deterministic differential evolution for one measured state."""
        if not isinstance(initial_state, PlantState):
            raise TypeError("offline capture optimization requires PlantState")
        if not math.isfinite(battery_voltage_v) or battery_voltage_v <= 0.0:
            raise ValueError("battery voltage must be finite and positive")
        bounds = [(-self.config.maximum_duty, self.config.maximum_duty)] * (
            self.config.segment_count
        )
        solution = differential_evolution(
            lambda values: self.rollout(initial_state, battery_voltage_v, values)[0],
            bounds,
            popsize=self.config.population_size,
            maxiter=self.config.maximum_iterations,
            tol=0.01,
            seed=self.config.random_seed,
            polish=True,
            workers=1,
            updating="immediate",
        )
        objective, best_time_s, best_state, best_window_inside = self.rollout(
            initial_state, battery_voltage_v, solution.x
        )
        return CaptureTrajectoryOptimizationResult(
            target_duties=tuple(float(value) for value in solution.x),
            objective=float(objective),
            solver_success=bool(solution.success),
            solver_evaluations=int(solution.nfev),
            best_time_s=float(best_time_s),
            best_state=best_state,
            reaches_capture_box=best_window_inside,
        )


class CaptureTrajectoryEnsembleOptimizer:
    """Minimize worst reach-set cost across fixed plant-uncertainty members."""

    def __init__(self, plant_parameters, config=None):
        if not plant_parameters:
            raise ValueError("capture ensemble requires at least one plant")
        self.config = config or CaptureTrajectoryOptimizationConfig()
        self.config.validate()
        self.members = tuple(
            CaptureTrajectoryOptimizer(self.config, selected)
            for selected in plant_parameters
        )

    def optimize(self, initial_state, battery_voltage_v):
        """Return one sequence minimizing the maximum member objective."""
        bounds = [(-self.config.maximum_duty, self.config.maximum_duty)] * (
            self.config.segment_count
        )

        def worst_objective(values):
            """Score the least favorable fixed uncertainty member."""
            return max(
                member.rollout(initial_state, battery_voltage_v, values)[0]
                for member in self.members
            )

        solution = differential_evolution(
            worst_objective,
            bounds,
            popsize=self.config.population_size,
            maxiter=self.config.maximum_iterations,
            tol=0.01,
            seed=self.config.random_seed,
            polish=True,
            workers=1,
            updating="immediate",
        )
        member_results = []
        for member in self.members:
            objective, best_time_s, best_state, window_inside = member.rollout(
                initial_state, battery_voltage_v, solution.x
            )
            member_results.append(
                CaptureTrajectoryOptimizationResult(
                    target_duties=tuple(float(value) for value in solution.x),
                    objective=float(objective),
                    solver_success=bool(solution.success),
                    solver_evaluations=int(solution.nfev),
                    best_time_s=float(best_time_s),
                    best_state=best_state,
                    reaches_capture_box=window_inside,
                )
            )
        return CaptureTrajectoryEnsembleResult(
            target_duties=tuple(float(value) for value in solution.x),
            worst_objective=float(solution.fun),
            solver_success=bool(solution.success),
            solver_evaluations=int(solution.nfev),
            member_results=tuple(member_results),
        )


def measured_capture_entry(path):
    """Load the first armed CAPTURE record from one Blue JSONL artifact."""
    for record in load_telemetry(path):
        if int(record["runtime_state"]) == 2 and int(record["controller_phase"]) == 4:
            return (
                PlantState(
                    arm_position_rad=float(record["arm_position_rad"]),
                    pendulum_position_rad=float(record["pendulum_position_rad"]),
                    arm_velocity_rad_s=float(record["arm_velocity_rad_s"]),
                    pendulum_velocity_rad_s=float(record["pendulum_velocity_rad_s"]),
                ),
                float(record["battery_v"]),
            )
    raise ValueError(f"{path} has no armed CAPTURE record")


def main(argv=None):
    """Optimize named measured entries and print stable machine-readable JSON."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--pendulum-inertia-scales",
        nargs="+",
        type=float,
        help=(
            "optimize one common trajectory against these fixed pendulum-inertia "
            "multipliers instead of optimizing one nominal plant"
        ),
    )
    parser.add_argument("--population-size", type=int)
    parser.add_argument("--maximum-iterations", type=int)
    parser.add_argument("--random-seed", type=int)
    arguments = parser.parse_args(argv)
    config = CaptureTrajectoryOptimizationConfig(
        population_size=(
            arguments.population_size
            if arguments.population_size is not None
            else CaptureTrajectoryOptimizationConfig.population_size
        ),
        maximum_iterations=(
            arguments.maximum_iterations
            if arguments.maximum_iterations is not None
            else CaptureTrajectoryOptimizationConfig.maximum_iterations
        ),
        random_seed=(
            arguments.random_seed
            if arguments.random_seed is not None
            else CaptureTrajectoryOptimizationConfig.random_seed
        ),
    )
    try:
        config.validate()
    except ValueError as error:
        parser.error(str(error))
    nominal = PredictiveCaptureOptimizer().plant_parameters
    scales = arguments.pendulum_inertia_scales
    if scales is not None:
        if any(not math.isfinite(scale) or scale <= 0.0 for scale in scales):
            parser.error("pendulum inertia scales must be finite and positive")
        optimizer = CaptureTrajectoryEnsembleOptimizer(
            tuple(
                dataclasses.replace(
                    nominal,
                    pendulum_pivot_inertia_kg_m2=(
                        nominal.pendulum_pivot_inertia_kg_m2 * scale
                    ),
                )
                for scale in scales
            ),
            config,
        )
    else:
        optimizer = CaptureTrajectoryOptimizer(config, nominal)
    results = []
    for path in arguments.logs:
        state, battery_voltage_v = measured_capture_entry(path)
        result = optimizer.optimize(state, battery_voltage_v)
        record = {
            "log": str(path),
            "battery_voltage_v": battery_voltage_v,
            **dataclasses.asdict(result),
        }
        if scales is not None:
            record["pendulum_inertia_scales"] = scales
        results.append(record)
    rendered = json.dumps(
        {
            "analysis": (
                "capture-trajectory-ensemble-optimization-v1"
                if scales is not None
                else "capture-trajectory-optimization-v1"
            ),
            "config": dataclasses.asdict(optimizer.config),
            "results": results,
        },
        indent=2,
        sort_keys=True,
    )
    if arguments.output is not None:
        arguments.output.parent.mkdir(parents=True, exist_ok=True)
        arguments.output.write_text(rendered + "\n", encoding="utf-8")
        print(f"OK output={arguments.output}")
    else:
        print(rendered)


if __name__ == "__main__":
    main()
