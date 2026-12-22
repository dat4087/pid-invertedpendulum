"""Evaluate native arm-excited free decay over deterministic uncertainty cases.

This is simulation evidence only. It exercises the deployable C++ controller
through the ordinary quantized sensor, estimator, motor, and nonlinear Furuta
plant path; passing cases do not authorize Blue motor output.
"""

import argparse
import csv
import dataclasses
import json
import math
from pathlib import Path

import yaml

from pidpendulum.contracts import Validity
from pidpendulum.native_controller import NativeArmPositionExcitationController

from .backend import SimBackend
from .mechanics import MechanicalParameters, PlantState, ReducedFurutaPlant
from .motor import MotorParameters, QuasiStaticMotor
from .runner import SimulationConfig, run_simulation
from .sensors import SensorModel, SensorParameters


@dataclasses.dataclass(frozen=True)
class UncertaintyCase:
    """One deterministic one-factor or combined-corner perturbation."""

    case_id: str
    excursion_sign: int = 1
    motor_constant_scale: float = 1.0
    arm_inertia_scale: float = 1.0
    arm_friction_scale: float = 1.0
    pendulum_inertia_scale: float = 1.0
    pendulum_friction_scale: float = 1.0
    battery_voltage_v: float = 7.4
    initial_pendulum_angle_rad: float = 0.0
    sensor_noise_counts: int = 0


@dataclasses.dataclass(frozen=True)
class CaseResult:
    """Acceptance metrics from one complete native-controller simulation."""

    case_id: str
    accepted: bool
    controller_aborted: bool
    final_phase: int
    peak_duty: float
    peak_arm_position_rad: float
    maximum_hold_error_rad: float
    final_settle_error_rad: float
    final_settle_speed_rad_s: float
    peak_pendulum_deflection_rad: float
    pendulum_valid_fraction: float


def load_profiles(excitation_path, robustness_path):
    """Load versioned YAML inputs whose structural schemas are tested separately."""
    excitation = yaml.safe_load(Path(excitation_path).read_text())
    robustness = yaml.safe_load(Path(robustness_path).read_text())
    if excitation.get("schema_version") != 1 or robustness.get("schema_version") != 1:
        raise ValueError("unsupported free-decay configuration schema")
    return excitation, robustness


def build_cases(config):
    """Build balanced directions for nominal, one-factor, and corner cases."""
    perturbations = [UncertaintyCase("nominal")]
    mapping = (
        ("motor", "motor_constant", "motor_constant_scale"),
        ("arm-inertia", "arm_inertia", "arm_inertia_scale"),
        ("arm-friction", "arm_viscous_friction", "arm_friction_scale"),
        ("pendulum-inertia", "pendulum_pivot_inertia", "pendulum_inertia_scale"),
        (
            "pendulum-friction",
            "pendulum_viscous_friction",
            "pendulum_friction_scale",
        ),
    )
    for label, config_key, field_name in mapping:
        for value in config["parameter_scales"][config_key]:
            if value != 1.0:
                perturbations.append(
                    dataclasses.replace(
                        UncertaintyCase(f"{label}-{value:g}"),
                        **{field_name: float(value)},
                    )
                )
    for value in config["battery_voltages_v"]:
        if value != 7.4:
            perturbations.append(
                dataclasses.replace(
                    UncertaintyCase(f"battery-{value:g}"),
                    battery_voltage_v=float(value),
                )
            )
    for value in config["initial_pendulum_angles_rad"]:
        if value != 0.0:
            perturbations.append(
                dataclasses.replace(
                    UncertaintyCase(f"initial-angle-{value:+.3f}"),
                    initial_pendulum_angle_rad=float(value),
                )
            )
    for value in config["sensor_noise_counts"]:
        if value:
            perturbations.append(
                dataclasses.replace(
                    UncertaintyCase(f"sensor-noise-{value}"),
                    sensor_noise_counts=int(value),
                )
            )
    # Combined corners expose interactions missed by one-factor sweeps without
    # pretending this small deterministic set is a statistical distribution.
    perturbations.extend(
        [
            UncertaintyCase(
                "corner-low-authority-heavy",
                motor_constant_scale=0.8,
                arm_inertia_scale=1.25,
                pendulum_inertia_scale=1.15,
                battery_voltage_v=6.5,
                sensor_noise_counts=8,
            ),
            UncertaintyCase(
                "corner-high-authority-light",
                motor_constant_scale=1.2,
                arm_inertia_scale=0.75,
                pendulum_inertia_scale=0.85,
                battery_voltage_v=8.5,
                sensor_noise_counts=8,
            ),
        ]
    )
    cases = []
    for perturbation in perturbations:
        for sign in config["excursion_signs"]:
            cases.append(
                dataclasses.replace(
                    perturbation,
                    case_id=f"{perturbation.case_id}-{'pos' if sign > 0 else 'neg'}",
                    excursion_sign=int(sign),
                )
            )
    return tuple(cases)


def run_case(case, excitation, robustness):
    """Run one perturbed plant and evaluate return, hold, excitation, and ADC."""
    mechanical = MechanicalParameters()
    mechanical = dataclasses.replace(
        mechanical,
        arm_inertia_kg_m2=(mechanical.arm_inertia_kg_m2 * case.arm_inertia_scale),
        arm_viscous_friction_n_m_s=(
            mechanical.arm_viscous_friction_n_m_s * case.arm_friction_scale
        ),
        pendulum_pivot_inertia_kg_m2=(
            mechanical.pendulum_pivot_inertia_kg_m2 * case.pendulum_inertia_scale
        ),
        pendulum_viscous_friction_n_m_s=(
            mechanical.pendulum_viscous_friction_n_m_s * case.pendulum_friction_scale
        ),
    )
    motor = MotorParameters()
    motor = dataclasses.replace(
        motor,
        torque_constant_n_m_a=(motor.torque_constant_n_m_a * case.motor_constant_scale),
        back_emf_v_s_rad=(motor.back_emf_v_s_rad * case.motor_constant_scale),
        bus_voltage_v=case.battery_voltage_v,
    )
    sensor = dataclasses.replace(
        SensorParameters(), slip_ring_noise_peak_counts=case.sensor_noise_counts
    )
    backend = SimBackend(
        plant=ReducedFurutaPlant(
            parameters=mechanical,
            initial_state=PlantState(
                pendulum_position_rad=case.initial_pendulum_angle_rad
            ),
        ),
        motor=QuasiStaticMotor(motor),
        sensors=SensorModel(sensor),
    )
    trajectory = excitation["trajectory"]
    gains = excitation["controller"]
    limits = excitation["limits"]
    controller = NativeArmPositionExcitationController(
        sample_period_s=excitation["control_period_s"],
        excursion_rad=case.excursion_sign * trajectory["excursion_rad"],
        outbound_duration_s=trajectory["outbound_duration_s"],
        return_duration_s=trajectory["return_duration_s"],
        position_gain_duty_per_rad=gains["position_gain_duty_per_rad"],
        velocity_gain_duty_per_rad_s=gains["velocity_gain_duty_per_rad_s"],
        maximum_duty=limits["maximum_duty"],
        maximum_duty_rate_per_s=limits["maximum_duty_rate_per_s"],
        maximum_position_error_rad=limits["maximum_position_error_rad"],
        maximum_arm_velocity_rad_s=limits["maximum_arm_velocity_rad_s"],
    )
    result = run_simulation(
        backend,
        controller=controller,
        config=SimulationConfig(duration_s=robustness["duration_s"]),
    )
    records = result.records
    hold_start_tick = round(
        robustness["settling_evaluation_start_s"] / excitation["control_period_s"]
    )
    settle_samples = records[-round(1.0 / excitation["control_period_s"]) :]
    decay_start_tick = round(
        (trajectory["outbound_duration_s"] + trajectory["return_duration_s"])
        / excitation["control_period_s"]
    )
    decay = records[decay_start_tick:]
    maximum_hold_error = max(
        abs(record.estimated_state.arm_position_rad)
        for record in records[hold_start_tick:]
    )
    final_error = max(
        abs(record.estimated_state.arm_position_rad) for record in settle_samples
    )
    final_speed = max(
        abs(record.estimated_state.arm_velocity_rad_s) for record in settle_samples
    )
    peak_pendulum = max(
        abs(record.true_state.pendulum_position_rad) for record in decay
    )
    valid_fraction = sum(
        bool(record.raw_sample.validity & Validity.PENDULUM_ADC) for record in decay
    ) / len(decay)
    peak_duty = max(abs(record.requested_action.duty) for record in records)
    acceptance = robustness["acceptance"]
    accepted = (
        not controller.aborted
        and controller.phase == 2
        and maximum_hold_error <= acceptance["maximum_return_error_rad"]
        and final_error <= acceptance["maximum_return_error_rad"]
        and final_speed <= acceptance["maximum_return_velocity_rad_s"]
        and peak_duty <= acceptance["maximum_duty"]
        and peak_pendulum >= acceptance["minimum_peak_pendulum_deflection_rad"]
        and valid_fraction >= acceptance["minimum_pendulum_valid_fraction"]
    )
    return CaseResult(
        case_id=case.case_id,
        accepted=accepted,
        controller_aborted=controller.aborted,
        final_phase=controller.phase,
        peak_duty=peak_duty,
        peak_arm_position_rad=max(
            abs(record.true_state.arm_position_rad) for record in records
        ),
        maximum_hold_error_rad=maximum_hold_error,
        final_settle_error_rad=final_error,
        final_settle_speed_rad_s=final_speed,
        peak_pendulum_deflection_rad=peak_pendulum,
        pendulum_valid_fraction=valid_fraction,
    )


def write_report(output, excitation, robustness, cases, results):
    """Persist complete inputs, per-case metrics, and a concise Markdown report."""
    output.mkdir(parents=True, exist_ok=False)
    payload = {
        "result_schema_version": 1,
        "excitation": excitation,
        "robustness": robustness,
        "cases": [dataclasses.asdict(case) for case in cases],
        "results": [dataclasses.asdict(result) for result in results],
        "interpretation": "Deterministic simulation evidence; no hardware authority.",
    }
    (output / "results.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n"
    )
    with (output / "results.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=[field.name for field in dataclasses.fields(CaseResult)],
        )
        writer.writeheader()
        writer.writerows(dataclasses.asdict(result) for result in results)
    failures = [result for result in results if not result.accepted]
    lines = [
        "# Arm-excited free-decay robustness",
        "",
        f"Accepted {len(results) - len(failures)} of {len(results)} deterministic cases.",
        "This is simulation evidence and does not authorize Blue motor output.",
        "",
        "| Metric | Worst observed |",
        "| --- | ---: |",
        f"| Peak duty | {max(result.peak_duty for result in results):.4f} |",
        f"| Hold error | {math.degrees(max(result.maximum_hold_error_rad for result in results)):.3f} deg |",
        f"| Final settle speed | {max(result.final_settle_speed_rad_s for result in results):.4f} rad/s |",
        f"| Minimum pendulum-valid fraction | {min(result.pendulum_valid_fraction for result in results):.3f} |",
        "",
    ]
    if failures:
        lines.extend(["## Failed cases", ""])
        lines.extend(f"- `{result.case_id}`" for result in failures)
    (output / "report.md").write_text("\n".join(lines) + "\n")


def main(argv=None):
    """Load profiles, run the native-controller sweep, and write fresh results."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--excitation", type=Path, required=True)
    parser.add_argument("--robustness", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    excitation, robustness = load_profiles(arguments.excitation, arguments.robustness)
    cases = build_cases(robustness)
    results = tuple(run_case(case, excitation, robustness) for case in cases)
    write_report(arguments.output, excitation, robustness, cases, results)
    accepted = sum(result.accepted for result in results)
    print(f"ROBUSTNESS_OK accepted={accepted}/{len(results)}")
    return 0 if accepted == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
