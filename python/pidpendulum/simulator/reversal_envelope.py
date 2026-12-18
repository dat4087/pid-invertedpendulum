"""Simulate starts and rapid equal-magnitude motor-command reversals.

Each independent case begins at downward rest with zero armature current, holds
positive DRIVE duty for a configured acceleration interval, and then switches
immediately to equal negative duty.  Unlike the default fast simulator, this
analysis integrates armature current as a fifth state so current cannot jump at
the reversal.  The averaged-PWM model omits switching ripple, supply sag,
thermal dynamics, hard stops, and detailed bridge recirculation; results are a
parameter-sensitivity projection, never powered-test authorization.
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import json
import math
import pathlib

import numpy as np
import yaml

from pidpendulum.contracts import Action, BridgeMode

from .mechanics import MechanicalParameters, PlantState, ReducedFurutaPlant
from .motor import InductiveDriveMotor, MotorParameters


@dataclasses.dataclass(frozen=True)
class ReversalEnvelopeConfig:
    """Versioned excitation, uncertainty, integration, and sampling settings."""

    analysis_id: str
    duty_fractions: tuple
    acceleration_duration_s: float
    reversal_duration_s: float
    motor_inductances_h: tuple
    integration_step_s: float
    sample_period_s: float

    def validate(self):
        """Reject ambiguous cases and timing that would break fixed-step replay."""
        if not self.analysis_id:
            raise ValueError("analysis identity is required")
        if not self.duty_fractions or len(set(self.duty_fractions)) != len(
            self.duty_fractions
        ):
            raise ValueError("unique duty fractions are required")
        if any(
            not math.isfinite(value) or not 0.0 < value <= 1.0
            for value in self.duty_fractions
        ):
            raise ValueError("duty fractions must be finite and in (0, 1]")
        if not self.motor_inductances_h or len(set(self.motor_inductances_h)) != len(
            self.motor_inductances_h
        ):
            raise ValueError("unique motor-inductance cases are required")
        if any(
            not math.isfinite(value) or value <= 0.0
            for value in self.motor_inductances_h
        ):
            raise ValueError("motor inductances must be finite and positive")
        durations = (self.acceleration_duration_s, self.reversal_duration_s)
        if any(not math.isfinite(value) or value <= 0.0 for value in durations):
            raise ValueError("both command intervals must be finite and positive")
        if self.integration_step_s <= 0.0 or self.sample_period_s <= 0.0:
            raise ValueError("integration and sampling intervals must be positive")
        for interval in (*durations, self.sample_period_s):
            ratio = interval / self.integration_step_s
            if not math.isclose(ratio, round(ratio), abs_tol=1e-12):
                raise ValueError(
                    "all intervals must be exact integration-step multiples"
                )


@dataclasses.dataclass(frozen=True)
class ReversalSummary:
    """Electrical and mechanical extrema from one duty/inductance case."""

    duty_fraction: float
    motor_inductance_h: float
    peak_start_current_a: float
    peak_reversal_current_a: float
    rms_current_a: float
    winding_i_squared_t_a2_s: float
    arm_velocity_at_reversal_rad_s: float
    peak_abs_arm_velocity_rad_s: float
    peak_abs_arm_position_rad: float
    peak_abs_pendulum_position_rad: float
    peak_abs_arm_torque_n_m: float
    current_zero_crossing_after_reversal_s: float | None


def _rk4_step(state, dt_s, action, plant, motor):
    """Advance the coupled four mechanical plus one electrical states."""

    def derivative(values):
        """Evaluate mechanics and winding dynamics at one RK4 stage."""
        motor_result = motor.evaluate(action, values[4])
        mechanical = plant.derivative(values[:4], motor_result.arm_torque_n_m)
        current = motor.current_derivative(action, values[2], values[4])
        return np.concatenate((mechanical, np.array([current])))

    k1 = derivative(state)
    k2 = derivative(state + 0.5 * dt_s * k1)
    k3 = derivative(state + 0.5 * dt_s * k2)
    k4 = derivative(state + dt_s * k3)
    return state + dt_s * (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0


def _simulate_case(config, plant_parameters, duty_fraction, inductance_h):
    """Run one isolated start/reversal case and retain a downsampled trace."""
    plant = ReducedFurutaPlant(parameters=plant_parameters)
    motor = InductiveDriveMotor(inductance_h=inductance_h)
    dt_s = config.integration_step_s
    total_s = config.acceleration_duration_s + config.reversal_duration_s
    step_count = round(total_s / dt_s)
    reversal_step = round(config.acceleration_duration_s / dt_s)
    sample_steps = round(config.sample_period_s / dt_s)
    state = np.concatenate((PlantState().as_array(), np.array([0.0])))
    currents = []
    torques = []
    arm_velocities = []
    arm_positions = []
    pendulum_positions = []
    trace = []
    velocity_at_reversal = None
    zero_crossing_s = None

    for step in range(step_count + 1):
        time_s = step * dt_s
        reversed_command = step >= reversal_step
        duty = -duty_fraction if reversed_command else duty_fraction
        action = Action(bridge_mode=BridgeMode.DRIVE, duty=duty)
        result = motor.evaluate(action, state[4])
        currents.append(float(state[4]))
        torques.append(result.arm_torque_n_m)
        arm_positions.append(float(state[0]))
        pendulum_positions.append(float(state[1]))
        arm_velocities.append(float(state[2]))
        if step == reversal_step:
            velocity_at_reversal = float(state[2])
        if (
            reversed_command
            and zero_crossing_s is None
            and step > reversal_step
            and currents[-2] > 0.0
            and currents[-1] <= 0.0
        ):
            zero_crossing_s = time_s - config.acceleration_duration_s
        if step % sample_steps == 0 or step == step_count:
            trace.append(
                {
                    "time_s": time_s,
                    "duty": duty,
                    "current_a": float(state[4]),
                    "arm_position_rad": float(state[0]),
                    "pendulum_position_rad": float(state[1]),
                    "arm_velocity_rad_s": float(state[2]),
                }
            )
        if step < step_count:
            state = _rk4_step(state, dt_s, action, plant, motor)

    start_currents = currents[: reversal_step + 1]
    reversal_currents = currents[reversal_step:]
    summary = ReversalSummary(
        duty_fraction=duty_fraction,
        motor_inductance_h=inductance_h,
        peak_start_current_a=max(abs(value) for value in start_currents),
        peak_reversal_current_a=max(abs(value) for value in reversal_currents),
        rms_current_a=math.sqrt(float(np.mean(np.square(currents)))),
        winding_i_squared_t_a2_s=float(np.trapezoid(np.square(currents), dx=dt_s)),
        arm_velocity_at_reversal_rad_s=velocity_at_reversal,
        peak_abs_arm_velocity_rad_s=max(abs(value) for value in arm_velocities),
        peak_abs_arm_position_rad=max(abs(value) for value in arm_positions),
        peak_abs_pendulum_position_rad=max(abs(value) for value in pendulum_positions),
        peak_abs_arm_torque_n_m=max(abs(value) for value in torques),
        current_zero_crossing_after_reversal_s=zero_crossing_s,
    )
    return summary, trace


def run_reversal_envelope(config, plant_parameters=None):
    """Run all duty/inductance combinations in deterministic sorted order."""
    config.validate()
    selected_plant = plant_parameters or MechanicalParameters()
    selected_plant.validate()
    results = []
    for inductance_h in sorted(config.motor_inductances_h):
        for duty_fraction in sorted(config.duty_fractions):
            summary, trace = _simulate_case(
                config, selected_plant, duty_fraction, inductance_h
            )
            results.append((summary, trace))
    return tuple(results), MotorParameters()


def _write_plot(path, results, reversal_time_s):
    """Write current traces with Blue reference ratings as comparison lines."""
    import matplotlib.pyplot as plt

    inductances = sorted({summary.motor_inductance_h for summary, _ in results})
    figure, axes = plt.subplots(len(inductances), 1, sharex=True, figsize=(11, 9))
    axes = np.atleast_1d(axes)
    for axis, inductance_h in zip(axes, inductances, strict=True):
        for summary, trace in results:
            if summary.motor_inductance_h != inductance_h:
                continue
            axis.plot(
                [sample["time_s"] for sample in trace],
                [sample["current_a"] for sample in trace],
                label=f"{100.0 * summary.duty_fraction:g}% duty",
            )
        axis.axvline(reversal_time_s, color="black", linestyle=":", linewidth=1.0)
        axis.axhline(1.2, color="tab:red", linestyle="--", linewidth=0.8)
        axis.axhline(-1.2, color="tab:red", linestyle="--", linewidth=0.8)
        axis.set_ylabel("current (A)")
        axis.set_title(f"assumed winding inductance {1000.0 * inductance_h:g} mH")
        axis.grid(True)
        axis.legend(ncol=3)
    axes[-1].set_xlabel("time (s); dotted line is command reversal")
    figure.suptitle("Simulated acceleration and equal-duty reversal current")
    figure.tight_layout()
    figure.savefig(path, dpi=160)
    plt.close(figure)


def write_reversal_envelope(output_directory, config, plant_profile, results, motor):
    """Write summary CSV, replayable JSON traces, and plot without overwriting."""
    output_directory.mkdir(parents=True, exist_ok=False)
    summaries = [dataclasses.asdict(summary) for summary, _trace in results]
    with (output_directory / "reversal_summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=summaries[0].keys())
        writer.writeheader()
        writer.writerows(summaries)
    payload = {
        "result_schema_version": 1,
        "analysis": dataclasses.asdict(config),
        "plant_profile": plant_profile,
        "motor_parameters": dataclasses.asdict(motor),
        "blue_reference_ratings": {
            "motor_connector_approximate_a": 1.0,
            "driver_average_a": 1.2,
            "driver_short_peak_a": 3.2,
        },
        "cases": [
            {"summary": summary, "trace": trace}
            for summary, (_original, trace) in zip(summaries, results, strict=True)
        ],
        "interpretation": (
            "Simulation sensitivity study using unmeasured inductance and fixed "
            "bus voltage; not hardware operating authority."
        ),
    }
    (output_directory / "reversal_envelope.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n"
    )
    _write_plot(
        output_directory / "reversal_current.png",
        results,
        config.acceleration_duration_s,
    )


def _load_profile(config_path):
    """Resolve the reversal configuration and referenced mechanical profile."""
    with config_path.open() as stream:
        analysis = yaml.safe_load(stream)
    config_root = config_path.parent.parent
    plant_path = config_root / "plant" / f"{analysis['plant_profile']}.yaml"
    with plant_path.open() as stream:
        plant_profile = yaml.safe_load(stream)
    config = ReversalEnvelopeConfig(
        analysis_id=analysis["analysis_id"],
        duty_fractions=tuple(float(value) for value in analysis["duty_fractions"]),
        acceleration_duration_s=float(analysis["acceleration_duration_s"]),
        reversal_duration_s=float(analysis["reversal_duration_s"]),
        motor_inductances_h=tuple(
            float(value) for value in analysis["motor_inductances_h"]
        ),
        integration_step_s=float(analysis["integration_step_s"]),
        sample_period_s=float(analysis["sample_period_s"]),
    )
    return config, MechanicalParameters(**plant_profile["parameters"]), plant_profile


def main(argv=None):
    """Run the configured simulation-only envelope and create one result bundle."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    arguments = parser.parse_args(argv)
    config, plant_parameters, plant_profile = _load_profile(arguments.config)
    results, motor = run_reversal_envelope(config, plant_parameters)
    write_reversal_envelope(arguments.output, config, plant_profile, results, motor)
    print(f"OK analysis={config.analysis_id} cases={len(results)}")


if __name__ == "__main__":
    main()
