"""Fit and evaluate local policies from optimized capture trajectories.

The policy stores normalized states and slew-limited expert duties from named
development trajectories. At each release it averages the nearest duties with
inverse-distance weights. An optional delayed rate-response/action embedding
tests whether short history resolves hidden plant differences. These compact
heuristics remain simulation-only until model-mismatch qualification passes.
"""

from __future__ import annotations

import argparse
import collections
import dataclasses
import json
import math
import statistics
import time
from pathlib import Path

import numpy as np

from pidpendulum.capture_trajectory_optimization import measured_capture_entry
from pidpendulum.contracts import Action, BridgeMode
from pidpendulum.predictive_capture import PredictiveCaptureOptimizer
from pidpendulum.simulator.mechanics import ReducedFurutaPlant
from pidpendulum.simulator.motor import CharacterizedMotor, MotorParameters


@dataclasses.dataclass(frozen=True)
class CapturePolicyConfig:
    """Feature scales, neighbor count, actuator bounds, and handoff criteria."""

    arm_excursion_scale_rad: float = 0.5
    arm_rate_scale_rad_s: float = 5.0
    pendulum_rate_scale_rad_s: float = 15.0
    neighbor_count: int = 5
    history_ticks: int = 0
    maximum_duty: float = 0.20
    maximum_duty_rate_per_s: float = 20.0
    control_period_s: float = 0.005
    capture_angle_rad: float = math.radians(12.0)
    capture_pendulum_rate_rad_s: float = 1.5
    capture_arm_rate_rad_s: float = 1.0
    capture_dwell_ticks: int = 3

    def validate(self):
        """Require positive finite normalization and bounded actuator settings."""
        positive = (
            self.arm_excursion_scale_rad,
            self.arm_rate_scale_rad_s,
            self.pendulum_rate_scale_rad_s,
            self.maximum_duty,
            self.maximum_duty_rate_per_s,
            self.control_period_s,
            self.capture_angle_rad,
            self.capture_pendulum_rate_rad_s,
            self.capture_arm_rate_rad_s,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in positive):
            raise ValueError("capture policy scales and limits must be positive")
        if self.maximum_duty > 1.0 or self.capture_angle_rad >= math.pi:
            raise ValueError("capture policy duty or angle exceeds normalized bounds")
        if (
            self.neighbor_count < 1
            or self.history_ticks < 0
            or self.capture_dwell_ticks < 1
        ):
            raise ValueError("positive neighbor and dwell counts are required")

    @property
    def feature_count(self):
        """Return current state plus optional rate-response/action history."""
        return 8 if self.history_ticks else 5


class TrajectoryLibraryCapturePolicy:
    """Inverse-distance duty policy over successful trajectory samples."""

    def __init__(self, features, duties, config=None):
        self.config = config or CapturePolicyConfig()
        self.config.validate()
        self.features = np.asarray(features, dtype=float)
        self.duties = np.asarray(duties, dtype=float)
        if (
            self.features.ndim != 2
            or self.features.shape[1] != self.config.feature_count
            or self.duties.shape != (len(self.features),)
            or len(self.features) < self.config.neighbor_count
            or not np.all(np.isfinite(self.features))
            or not np.all(np.isfinite(self.duties))
        ):
            raise ValueError("capture policy library has invalid shape or values")
        if np.max(np.abs(self.duties)) > self.config.maximum_duty + 1e-12:
            raise ValueError("capture policy library exceeds configured duty")

    def instantaneous_feature(self, state, arm_origin_rad):
        """Map one periodic state and latched arm origin into normalized fields."""
        error = math.atan2(
            math.sin(state.pendulum_position_rad - math.pi),
            math.cos(state.pendulum_position_rad - math.pi),
        )
        return np.array(
            [
                math.sin(error),
                math.cos(error),
                (state.arm_position_rad - arm_origin_rad)
                / self.config.arm_excursion_scale_rad,
                state.arm_velocity_rad_s / self.config.arm_rate_scale_rad_s,
                state.pendulum_velocity_rad_s / self.config.pendulum_rate_scale_rad_s,
            ]
        )

    def feature(
        self,
        state,
        arm_origin_rad,
        history_state=None,
        history_duty=0.0,
    ):
        """Add a delayed state/action embedding when history is configured."""
        current = self.instantaneous_feature(state, arm_origin_rad)
        if not self.config.history_ticks:
            return current
        delayed_state = history_state if history_state is not None else state
        return np.concatenate(
            (
                current,
                [
                    (state.arm_velocity_rad_s - delayed_state.arm_velocity_rad_s)
                    / self.config.arm_rate_scale_rad_s,
                    (
                        state.pendulum_velocity_rad_s
                        - delayed_state.pendulum_velocity_rad_s
                    )
                    / self.config.pendulum_rate_scale_rad_s,
                    history_duty / self.config.maximum_duty,
                ],
            )
        )

    def requested_duty(
        self,
        state,
        arm_origin_rad,
        history_state=None,
        history_duty=0.0,
    ):
        """Return bounded inverse-distance duty and deterministic lookup time."""
        query = self.feature(state, arm_origin_rad, history_state, history_duty)
        distances = np.sum((self.features - query) ** 2, axis=1)
        count = self.config.neighbor_count
        nearest = np.argpartition(distances, count - 1)[:count]
        weights = 1.0 / (distances[nearest] + 1e-6)
        duty = float(np.sum(self.duties[nearest] * weights) / np.sum(weights))
        return max(-self.config.maximum_duty, min(self.config.maximum_duty, duty))


def optimized_trajectory_examples(result, plant_parameters, config=None):
    """Reconstruct state/duty expert samples from one offline result record."""
    initial, battery_voltage_v = measured_capture_entry(result["log"])
    arm_origin_rad = initial.arm_position_rad
    scales = result.get("plant_parameter_scales", {})
    selected_plant = dataclasses.replace(
        plant_parameters,
        arm_inertia_kg_m2=(
            plant_parameters.arm_inertia_kg_m2
            * float(scales.get("arm_inertia_scale", 1.0))
        ),
        pendulum_pivot_inertia_kg_m2=(
            plant_parameters.pendulum_pivot_inertia_kg_m2
            * float(scales.get("pendulum_inertia_scale", 1.0))
        ),
    )
    plant = ReducedFurutaPlant(selected_plant, initial)
    motor = CharacterizedMotor(
        electrical_parameters=dataclasses.replace(
            MotorParameters(), bus_voltage_v=battery_voltage_v
        )
    )
    config = config or CapturePolicyConfig()
    temporary = TrajectoryLibraryCapturePolicy(
        np.zeros((config.neighbor_count, config.feature_count)),
        np.zeros(config.neighbor_count),
        config,
    )
    features = []
    duties = []
    duty = 0.0
    history = collections.deque(maxlen=config.history_ticks + 1)
    history.append((plant.state, duty))
    maximum_change = config.maximum_duty_rate_per_s * config.control_period_s
    for target in result["target_duties"]:
        for _ in range(round(0.10 / config.control_period_s)):
            duty = max(duty - maximum_change, min(duty + maximum_change, target))
            history_state, history_duty = history[0]
            features.append(
                temporary.feature(
                    plant.state, arm_origin_rad, history_state, history_duty
                )
            )
            duties.append(duty)
            action = Action(bridge_mode=BridgeMode.DRIVE, duty=float(duty))
            plant.step_rk4(
                config.control_period_s,
                lambda velocity, selected=action: (
                    motor.evaluate(selected, velocity).arm_torque_n_m
                ),
            )
            history.append((plant.state, duty))
    return np.asarray(features), np.asarray(duties)


def fit_trajectory_library(optimization_payload, development_count=4, config=None):
    """Fit a full-resolution library from development results only."""
    results = optimization_payload["results"]
    if development_count < 1 or development_count > len(results):
        raise ValueError("development count must select available results")
    plant_parameters = PredictiveCaptureOptimizer().plant_parameters
    examples = [
        optimized_trajectory_examples(result, plant_parameters, config)
        for result in results[:development_count]
    ]
    return TrajectoryLibraryCapturePolicy(
        np.vstack([example[0] for example in examples]),
        np.hstack([example[1] for example in examples]),
        config,
    )


def evaluate_policy(
    policy,
    result,
    maximum_duration_s=3.0,
    initial_state=None,
    battery_voltage_v=None,
    plant_parameters=None,
):
    """Return closed-loop reach time and median lookup latency for one scenario."""
    measured_initial, measured_battery_voltage_v = measured_capture_entry(result["log"])
    initial = initial_state or measured_initial
    battery_voltage_v = battery_voltage_v or measured_battery_voltage_v
    arm_origin_rad = initial.arm_position_rad
    plant = ReducedFurutaPlant(
        plant_parameters or PredictiveCaptureOptimizer().plant_parameters, initial
    )
    motor = CharacterizedMotor(
        electrical_parameters=dataclasses.replace(
            MotorParameters(), bus_voltage_v=battery_voltage_v
        )
    )
    duty = 0.0
    history = collections.deque(maxlen=policy.config.history_ticks + 1)
    history.append((plant.state, duty))
    dwell = 0
    lookup_times = []
    maximum_change = (
        policy.config.maximum_duty_rate_per_s * policy.config.control_period_s
    )
    ticks = round(maximum_duration_s / policy.config.control_period_s)
    for tick in range(ticks):
        start = time.perf_counter()
        history_state, history_duty = history[0]
        requested = policy.requested_duty(
            plant.state, arm_origin_rad, history_state, history_duty
        )
        lookup_times.append(time.perf_counter() - start)
        duty = max(duty - maximum_change, min(duty + maximum_change, requested))
        action = Action(bridge_mode=BridgeMode.DRIVE, duty=duty)
        # Fine integration remains truth for evaluation; policy features update
        # only at the actual 5 ms control boundary.
        for _ in range(20):
            plant.step_rk4(
                0.00025,
                lambda velocity, selected=action: (
                    motor.evaluate(selected, velocity).arm_torque_n_m
                ),
            )
        history.append((plant.state, duty))
        state = plant.state
        error = abs(
            math.atan2(
                math.sin(state.pendulum_position_rad - math.pi),
                math.cos(state.pendulum_position_rad - math.pi),
            )
        )
        inside = (
            error <= policy.config.capture_angle_rad
            and abs(state.pendulum_velocity_rad_s)
            <= policy.config.capture_pendulum_rate_rad_s
            and abs(state.arm_velocity_rad_s) <= policy.config.capture_arm_rate_rad_s
        )
        dwell = dwell + 1 if inside else 0
        if dwell >= policy.config.capture_dwell_ticks:
            return (tick + 1) * policy.config.control_period_s, statistics.median(
                lookup_times
            )
    return None, statistics.median(lookup_times)


def main(argv=None):
    """Fit development trajectories, evaluate all cases, and write JSON evidence."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("optimization", type=Path)
    parser.add_argument("--development-count", type=int, default=4)
    parser.add_argument("--neighbor-count", type=int, default=5)
    parser.add_argument("--history-ticks", type=int, default=0)
    parser.add_argument("--output", required=True, type=Path)
    arguments = parser.parse_args(argv)
    payload = json.loads(arguments.optimization.read_text(encoding="utf-8"))
    policy = fit_trajectory_library(
        payload,
        arguments.development_count,
        CapturePolicyConfig(
            neighbor_count=arguments.neighbor_count,
            history_ticks=arguments.history_ticks,
        ),
    )
    evaluations = []
    for index, result in enumerate(payload["results"]):
        reach_time_s, lookup_time_s = evaluate_policy(policy, result)
        evaluations.append(
            {
                "log": result["log"],
                "holdout": index >= arguments.development_count,
                "reach_time_s": reach_time_s,
                "lookup_time_s": lookup_time_s,
            }
        )
    rendered = json.dumps(
        {
            "analysis": "trajectory-library-capture-policy-v1",
            "development_count": arguments.development_count,
            "neighbor_count": arguments.neighbor_count,
            "history_ticks": arguments.history_ticks,
            "library_samples": len(policy.features),
            "config": dataclasses.asdict(policy.config),
            "evaluations": evaluations,
        },
        indent=2,
        sort_keys=True,
    )
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(rendered + "\n", encoding="utf-8")
    reached = sum(item["reach_time_s"] is not None for item in evaluations)
    print(f"OK reached={reached}/{len(evaluations)} output={arguments.output}")


if __name__ == "__main__":
    main()
