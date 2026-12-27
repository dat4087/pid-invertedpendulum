"""Evaluate bounded ensemble predictive capture from measured entry states.

This remains a simulation-only feasibility harness. It resets nonlinear plant
truth at each measured CAPTURE entry, replans at the 5 ms control boundary,
and applies only the selected first move. No result from this module is a Blue
command or runtime configuration.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import statistics
import time
from pathlib import Path

from pidpendulum.capture_trajectory_optimization import measured_capture_entry
from pidpendulum.predictive_capture import (
    PredictiveCaptureConfig,
    PredictiveCaptureEnsembleOptimizer,
)
from pidpendulum.simulator.mechanics import ReducedFurutaPlant
from pidpendulum.simulator.motor import CharacterizedMotor, MotorParameters


def evaluate_entry(optimizer, log_path, maximum_duration_s=3.0):
    """Return capture time and decision latency for one measured initial state."""
    initial, battery_voltage_v = measured_capture_entry(log_path)
    plant = ReducedFurutaPlant(optimizer.plant_parameters, initial)
    motor = CharacterizedMotor(
        electrical_parameters=dataclasses.replace(
            MotorParameters(), bus_voltage_v=battery_voltage_v
        )
    )
    previous_duty = 0.0
    dwell = 0
    decision_times = []
    ticks = round(maximum_duration_s / optimizer.config.control_period_s)
    for tick in range(ticks):
        started = time.perf_counter()
        result = optimizer.optimize(plant.state, battery_voltage_v, previous_duty)
        decision_times.append(time.perf_counter() - started)
        previous_duty = result.action.duty
        # Fine truth integration prevents the optimizer's 5 ms prediction step
        # from also defining the evaluation plant's numerical accuracy.
        for _ in range(20):
            plant.step_rk4(
                optimizer.config.control_period_s / 20.0,
                lambda velocity, selected=result.action: (
                    motor.evaluate(selected, velocity).arm_torque_n_m
                ),
            )
        state = plant.state
        upright_error = abs(
            math.atan2(
                math.sin(state.pendulum_position_rad - math.pi),
                math.cos(state.pendulum_position_rad - math.pi),
            )
        )
        inside = (
            upright_error <= optimizer.config.upright_angle_scale_rad
            and abs(state.pendulum_velocity_rad_s)
            <= optimizer.config.pendulum_rate_scale_rad_s
            and abs(state.arm_velocity_rad_s) <= optimizer.config.arm_rate_scale_rad_s
        )
        dwell = dwell + 1 if inside else 0
        if dwell >= 3:
            return {
                "reach_time_s": (tick + 1) * optimizer.config.control_period_s,
                "median_decision_time_s": statistics.median(decision_times),
                "maximum_decision_time_s": max(decision_times),
            }
    return {
        "reach_time_s": None,
        "median_decision_time_s": statistics.median(decision_times),
        "maximum_decision_time_s": max(decision_times),
    }


def main(argv=None):
    """Evaluate every log named by an optimization artifact and write JSON."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("entries", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--capture-violation-weight", type=float, default=0.0)
    arguments = parser.parse_args(argv)
    payload = json.loads(arguments.entries.read_text(encoding="utf-8"))
    optimizer = PredictiveCaptureEnsembleOptimizer(
        PredictiveCaptureConfig(
            capture_violation_weight=arguments.capture_violation_weight
        )
    )
    evaluations = []
    for entry in payload["results"]:
        evaluations.append(
            {
                "log": entry["log"],
                **evaluate_entry(optimizer, Path(entry["log"])),
            }
        )
    rendered = json.dumps(
        {
            "analysis": "bounded-ensemble-predictive-capture-v1",
            "config": dataclasses.asdict(optimizer.config),
            "pendulum_inertia_scales": optimizer.pendulum_inertia_scales,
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
