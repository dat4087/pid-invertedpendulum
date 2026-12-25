"""Evaluate simulation-only energy swing-up without a balance handoff.

The sweep compares duty authority and arm-centering gain from identical
downward rest. It reports energy acquisition, closest upright approach,
capture-window entry, terminal aborts, arm motion, and quasi-static modeled
current. Reaching a capture window only latches STANDBY; this analysis cannot
claim upright stabilization because no balance controller is installed.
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

from .backend import SimBackend
from .controllers import EnergySwingUpController
from .mechanics import MechanicalParameters, ReducedFurutaPlant
from .motor import CharacterizedMotor, EffectiveDriveParameters
from .runner import SimulationConfig, run_simulation
from .sensors import SensorModel, SensorParameters


@dataclasses.dataclass(frozen=True)
class SwingUpSensorCase:
    """One physical gap location plus noise and dropout sensitivity settings."""

    case_id: str
    dead_zone_center_rad: float
    dead_zone_width_rad: float
    noise_peak_counts: int = 0
    dropout_period_samples: int = 0
    dropout_duration_samples: int = 0
    dropout_start_sample: int = 1
    maximum_propagation_s: float = 0.05

    def sensor_parameters(self):
        """Convert mechanical gap settings using the measured negative polarity."""
        if not self.case_id:
            raise ValueError("sensor case identity is required")
        if not 0.0 < self.dead_zone_width_rad < 2.0 * math.pi:
            raise ValueError("sensor dead-zone width must be in (0, 2*pi)")
        parameters = SensorParameters(
            pendulum_track_start_rad=(
                -self.dead_zone_center_rad + 0.5 * self.dead_zone_width_rad
            ),
            pendulum_electrical_span_rad=(2.0 * math.pi - self.dead_zone_width_rad),
            pendulum_sign=-1,
            slip_ring_noise_peak_counts=self.noise_peak_counts,
            slip_ring_dropout_period_samples=self.dropout_period_samples,
            slip_ring_dropout_duration_samples=self.dropout_duration_samples,
            slip_ring_dropout_start_sample=self.dropout_start_sample,
            pendulum_max_propagation_s=self.maximum_propagation_s,
        )
        parameters.validate()
        return parameters


@dataclasses.dataclass(frozen=True)
class SwingUpEvaluationConfig:
    """Sweep axes, controller settings, timing, capture, and abort boundaries."""

    analysis_id: str
    duty_limits: tuple
    arm_position_gains: tuple
    energy_gain: float
    arm_velocity_gain: float
    maximum_duty_rate_per_s: float
    duration_s: float
    control_period_s: float
    integration_step_s: float
    maximum_arm_velocity_rad_s: float
    capture_angle_rad: float
    capture_rate_rad_s: float
    drive_model: str = "effective-characterized-v2"
    sensor_cases: tuple = ()

    def validate(self):
        """Reject invalid sweep axes, timing ratios, and nested boundaries."""
        if not self.analysis_id:
            raise ValueError("analysis identity is required")
        if self.drive_model != "effective-characterized-v2":
            raise ValueError("swing-up evaluation requires the characterized v2 drive")
        if not self.duty_limits or len(set(self.duty_limits)) != len(self.duty_limits):
            raise ValueError("unique duty limits are required")
        if any(not 0.0 < value <= 1.0 for value in self.duty_limits):
            raise ValueError("duty limits must be in (0, 1]")
        if not self.arm_position_gains or len(set(self.arm_position_gains)) != len(
            self.arm_position_gains
        ):
            raise ValueError("unique arm position gains are required")
        if any(value < 0.0 for value in self.arm_position_gains):
            raise ValueError("arm position gains must be nonnegative")
        positive = (
            self.energy_gain,
            self.maximum_duty_rate_per_s,
            self.duration_s,
            self.control_period_s,
            self.integration_step_s,
            self.maximum_arm_velocity_rad_s,
            self.capture_angle_rad,
            self.capture_rate_rad_s,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in positive):
            raise ValueError("timing, limits, and energy gain must be positive")
        if self.arm_velocity_gain < 0.0:
            raise ValueError("arm velocity gain must be nonnegative")
        case_ids = [case.case_id for case in self.sensor_cases]
        if len(case_ids) != len(set(case_ids)):
            raise ValueError("sensor case identities must be unique")
        for case in self.sensor_cases:
            case.sensor_parameters()
        for interval in (self.duration_s, self.control_period_s):
            ratio = interval / self.integration_step_s
            if not math.isclose(ratio, round(ratio), abs_tol=1e-12):
                raise ValueError("run intervals must be integration-step multiples")


@dataclasses.dataclass(frozen=True)
class SwingUpSummary:
    """Outcome and extrema for one duty/arm-centering case."""

    sensor_case_id: str
    duty_limit: float
    arm_position_gain: float
    capture_ready: bool
    aborted: bool
    first_capture_time_s: float | None
    maximum_pendulum_energy_fraction: float
    minimum_upright_error_rad: float
    peak_abs_arm_position_rad: float
    peak_abs_arm_velocity_rad_s: float
    peak_abs_pendulum_velocity_rad_s: float
    peak_abs_duty: float
    peak_abs_modeled_current_a: float
    rms_modeled_current_a: float


def _upright_error(angle_rad):
    """Return the absolute shortest angular distance from upright."""
    return abs(math.atan2(math.sin(angle_rad - math.pi), math.cos(angle_rad - math.pi)))


def _run_case(config, plant_parameters, sensor_case, duty_limit, arm_position_gain):
    """Run one case through the standard estimator/controller/backend pipeline."""
    # EffectiveDriveParameters already contain total moving arm loss. Remove
    # the historical independent viscous placeholder to avoid double-counting.
    characterized_plant = dataclasses.replace(
        plant_parameters, arm_viscous_friction_n_m_s=0.0
    )
    backend = SimBackend(
        plant=ReducedFurutaPlant(parameters=characterized_plant),
        motor=CharacterizedMotor(EffectiveDriveParameters()),
        sensors=SensorModel(sensor_case.sensor_parameters()),
        integration_step_s=config.integration_step_s,
    )
    controller = EnergySwingUpController(
        pendulum_mass_kg=plant_parameters.pendulum_mass_kg,
        pendulum_com_m=plant_parameters.pendulum_com_m,
        pendulum_inertia_kg_m2=plant_parameters.pendulum_pivot_inertia_kg_m2,
        gravity_m_s2=plant_parameters.gravity_m_s2,
        energy_gain=config.energy_gain,
        arm_position_gain=arm_position_gain,
        arm_velocity_gain=config.arm_velocity_gain,
        maximum_duty=duty_limit,
        maximum_duty_rate_per_s=config.maximum_duty_rate_per_s,
        startup_rate_threshold_rad_s=0.0,
        capture_angle_rad=config.capture_angle_rad,
        capture_rate_rad_s=config.capture_rate_rad_s,
        maximum_arm_velocity_rad_s=config.maximum_arm_velocity_rad_s,
    )
    result = run_simulation(
        backend,
        controller=controller,
        config=SimulationConfig(
            duration_s=config.duration_s,
            control_period_s=config.control_period_s,
            visualization_period_s=config.control_period_s,
            maximum_modeled_motor_current_a=1.0,
        ),
    )
    records = result.records
    energy_fractions = [
        controller.pendulum_energy_j(record.true_state) / controller.target_energy_j
        for record in records
    ]
    upright_errors = [
        _upright_error(record.true_state.pendulum_position_rad) for record in records
    ]
    capture_times = [
        record.release_time_ns / 1_000_000_000
        for record, error in zip(records, upright_errors, strict=True)
        if error <= config.capture_angle_rad
        and abs(record.true_state.pendulum_velocity_rad_s) <= config.capture_rate_rad_s
    ]
    currents = np.array([record.motor_current_a for record in records])
    summary = SwingUpSummary(
        sensor_case_id=sensor_case.case_id,
        duty_limit=duty_limit,
        arm_position_gain=arm_position_gain,
        capture_ready=controller.capture_ready,
        aborted=controller.aborted,
        first_capture_time_s=capture_times[0] if capture_times else None,
        maximum_pendulum_energy_fraction=max(energy_fractions),
        minimum_upright_error_rad=min(upright_errors),
        peak_abs_arm_position_rad=max(
            abs(record.true_state.arm_position_rad) for record in records
        ),
        peak_abs_arm_velocity_rad_s=max(
            abs(record.true_state.arm_velocity_rad_s) for record in records
        ),
        peak_abs_pendulum_velocity_rad_s=max(
            abs(record.true_state.pendulum_velocity_rad_s) for record in records
        ),
        peak_abs_duty=max(abs(record.applied_action.duty) for record in records),
        peak_abs_modeled_current_a=float(np.max(np.abs(currents))),
        rms_modeled_current_a=float(np.sqrt(np.mean(np.square(currents)))),
    )
    trace = [
        {
            "time_s": record.release_time_ns / 1_000_000_000,
            "arm_position_rad": record.true_state.arm_position_rad,
            "pendulum_position_rad": record.true_state.pendulum_position_rad,
            "pendulum_energy_fraction": energy_fraction,
            "duty": record.applied_action.duty,
            "modeled_current_a": record.motor_current_a,
        }
        for record, energy_fraction in zip(records, energy_fractions, strict=True)
    ]
    return summary, trace


def run_swing_up_evaluation(config, plant_parameters=None):
    """Run every configured case from identical rest in stable output order."""
    config.validate()
    selected_plant = plant_parameters or MechanicalParameters()
    selected_plant.validate()
    sensor_cases = config.sensor_cases or (
        SwingUpSensorCase(
            case_id="measured-before-down-gap",
            dead_zone_center_rad=-0.359758253922,
            dead_zone_width_rad=0.220592509606,
        ),
    )
    return tuple(
        _run_case(config, selected_plant, sensor_case, duty, gain)
        for sensor_case in sensor_cases
        for duty in sorted(config.duty_limits)
        for gain in sorted(config.arm_position_gains)
    )


def _write_plot(path, results):
    """Plot energy acquisition and current versus both controller sweep axes."""
    import matplotlib.pyplot as plt

    figure, axes = plt.subplots(1, 2, figsize=(12, 5))
    groups = sorted(
        {
            (summary.sensor_case_id, summary.arm_position_gain)
            for summary, _trace in results
        }
    )
    for sensor_case_id, gain in groups:
        selected = [
            summary
            for summary, _trace in results
            if summary.sensor_case_id == sensor_case_id
            and summary.arm_position_gain == gain
        ]
        duty_percent = [100.0 * summary.duty_limit for summary in selected]
        axes[0].plot(
            duty_percent,
            [summary.maximum_pendulum_energy_fraction for summary in selected],
            marker="o",
            label=f"{sensor_case_id}, Kp={gain:g}",
        )
        axes[1].plot(
            duty_percent,
            [summary.peak_abs_modeled_current_a for summary in selected],
            marker="o",
            label=f"{sensor_case_id}, Kp={gain:g}",
        )
    axes[0].axhline(1.0, color="black", linestyle="--", linewidth=0.8)
    axes[1].axhline(1.0, color="tab:orange", linestyle="--", linewidth=0.8)
    axes[1].axhline(1.2, color="tab:red", linestyle="--", linewidth=0.8)
    axes[0].set_ylabel("maximum pendulum energy / upright target")
    axes[1].set_ylabel("peak modeled current (A)")
    for axis in axes:
        axis.set_xlabel("duty limit (%)")
        axis.grid(True)
        axis.legend()
    figure.suptitle("Simulation-only energy swing-up evaluation")
    figure.tight_layout()
    figure.savefig(path, dpi=160)
    plt.close(figure)


def write_swing_up_evaluation(output_directory, config, plant_profile, results):
    """Write summary, traces, and review plot to a new result directory."""
    output_directory.mkdir(parents=True, exist_ok=False)
    summaries = [dataclasses.asdict(summary) for summary, _trace in results]
    with (output_directory / "swing_up_summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=summaries[0].keys())
        writer.writeheader()
        writer.writerows(summaries)
    payload = {
        "result_schema_version": 1,
        "analysis": dataclasses.asdict(config),
        "plant_profile": plant_profile,
        "cases": [
            {"summary": summary, "trace": trace}
            for summary, (_original, trace) in zip(summaries, results, strict=True)
        ],
        "interpretation": (
            "Simulation-only no-balance swing-up evaluation; capture readiness "
            "is not upright stabilization or hardware operating authority."
        ),
    }
    (output_directory / "swing_up_evaluation.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n"
    )
    _write_plot(output_directory / "swing_up_evaluation.png", results)


def _load_profile(config_path):
    """Load one analysis profile and its named mechanical plant profile."""
    with config_path.open() as stream:
        analysis = yaml.safe_load(stream)
    config_root = config_path.parent.parent
    plant_path = config_root / "plant" / f"{analysis['plant_profile']}.yaml"
    with plant_path.open() as stream:
        plant_profile = yaml.safe_load(stream)
    fields = {
        field.name: analysis[field.name]
        for field in dataclasses.fields(SwingUpEvaluationConfig)
        if field.name != "sensor_cases"
    }
    fields["duty_limits"] = tuple(float(value) for value in fields["duty_limits"])
    fields["arm_position_gains"] = tuple(
        float(value) for value in fields["arm_position_gains"]
    )
    fields["sensor_cases"] = tuple(
        SwingUpSensorCase(**case) for case in analysis.get("sensor_cases", ())
    )
    config = SwingUpEvaluationConfig(**fields)
    return config, MechanicalParameters(**plant_profile["parameters"]), plant_profile


def main(argv=None):
    """Execute a configured no-balance sweep and write its result bundle."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    arguments = parser.parse_args(argv)
    config, plant_parameters, plant_profile = _load_profile(arguments.config)
    results = run_swing_up_evaluation(config, plant_parameters)
    write_swing_up_evaluation(arguments.output, config, plant_profile, results)
    print(f"OK analysis={config.analysis_id} cases={len(results)}")


if __name__ == "__main__":
    main()
