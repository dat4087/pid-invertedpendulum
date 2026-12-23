"""Compare stalled and capturing swing-up trajectories on one plant model.

The report reconstructs the capture-aware controller's energy calculation from
the same estimated state delivered at each control release.  It separates raw
energy pumping, arm-centering correction, command clipping, slew-limited duty,
and motor work so a duty threshold is not mistaken for a plant parameter.
This command is simulation-only and cannot select or actuate physical I/O.
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import json
import math
import pathlib

import numpy as np

from pidpendulum.contracts import ControllerMode, Validity

from .balance_design import load_balance_plant_profile
from .balance_evaluation import load_upright_observer_config
from .hybrid_evaluation import load_hybrid_config, run_hybrid_evaluation


@dataclasses.dataclass(frozen=True)
class SwingUpDiagnosticSummary:
    """Outcome plus energy-transfer and actuator metrics for one duty limit."""

    duty_limit: float
    accepted: bool
    final_mode: str
    capture_time_s: float | None
    fault_time_s: float | None
    invalid_pendulum_position_samples: int
    closest_upright_error_deg: float
    maximum_pendulum_energy_fraction: float
    maximum_total_energy_j: float
    net_motor_work_j: float
    positive_motor_work_j: float
    saturation_fraction: float
    command_reversals: int
    pendulum_span_revolutions: float
    arm_span_revolutions: float
    peak_pendulum_speed_rad_s: float


def _controller_trace(config, records, plant):
    """Reconstruct unsaturated swing-up terms from released estimated states."""
    target_energy_j = (
        2.0 * plant.pendulum_mass_kg * plant.gravity_m_s2 * plant.pendulum_com_m
    )
    rows = []
    for record in records:
        state = record.estimated_state
        upright_error = math.atan2(
            math.sin(state.pendulum_position_rad - math.pi),
            math.cos(state.pendulum_position_rad - math.pi),
        )
        energy_j = (
            0.5 * plant.pendulum_pivot_inertia_kg_m2 * state.pendulum_velocity_rad_s** 2
            + plant.pendulum_mass_kg
            * plant.gravity_m_s2
            * plant.pendulum_com_m
            * (1.0 - math.cos(state.pendulum_position_rad))
        )
        target_scale = (
            config.near_target_energy_scale
            if abs(upright_error) <= config.energy_transition_angle_rad
            else config.far_target_energy_scale
        )
        shaped_target_j = target_scale * target_energy_j
        energy_error_fraction = (shaped_target_j - energy_j) / shaped_target_j
        phase_rate = state.pendulum_velocity_rad_s * math.cos(
            state.pendulum_position_rad
        )
        if abs(phase_rate) < config.startup_rate_threshold_rad_s:
            pump_duty = config.startup_duty
        else:
            pump_duty = (
                -config.swing_energy_gain
                * energy_error_fraction
                * math.copysign(1.0, phase_rate)
            )
        centering_duty = (
            -config.swing_arm_position_gain * state.arm_position_rad
            - config.swing_arm_velocity_gain * state.arm_velocity_rad_s
        )
        rows.append(
            {
                "time_s": record.release_time_ns * 1e-9,
                "pendulum_energy_j": energy_j,
                "physical_target_energy_j": target_energy_j,
                "shaped_target_energy_j": shaped_target_j,
                "energy_error_fraction": energy_error_fraction,
                "phase_rate_rad_s": phase_rate,
                "pump_duty_unclipped": pump_duty,
                "centering_duty": centering_duty,
                "combined_duty_unclipped": pump_duty + centering_duty,
                "applied_duty": record.applied_action.duty,
                "motor_power_w": (
                    record.motor_torque_n_m * record.true_state.arm_velocity_rad_s
                ),
                "total_mechanical_energy_j": record.energy_j,
                "arm_position_rad": record.true_state.arm_position_rad,
                "pendulum_position_rad": record.true_state.pendulum_position_rad,
                "arm_velocity_rad_s": record.true_state.arm_velocity_rad_s,
                "pendulum_velocity_rad_s": (record.true_state.pendulum_velocity_rad_s),
                "upright_error_rad": math.atan2(
                    math.sin(record.true_state.pendulum_position_rad - math.pi),
                    math.cos(record.true_state.pendulum_position_rad - math.pi),
                ),
                "pendulum_position_valid": bool(
                    state.validity & Validity.PENDULUM_POSITION
                ),
            }
        )
    return rows


def _summarize(config, summary, modes, rows):
    """Reduce one trace to metrics that distinguish stall from excess motion."""
    capture_s = summary.first_capture_time_s
    swing = [row for row in rows if capture_s is None or row["time_s"] < capture_s]
    duty = np.asarray([row["applied_duty"] for row in swing])
    power = np.asarray([row["motor_power_w"] for row in swing])
    active_signs = np.sign(duty[np.abs(duty) >= 0.02])
    dt_s = config.control_period_s
    pendulum = np.asarray([row["pendulum_position_rad"] for row in swing])
    arm = np.asarray([row["arm_position_rad"] for row in swing])
    fault_indices = [
        index for index, mode in enumerate(modes) if mode is ControllerMode.FAULT
    ]
    return SwingUpDiagnosticSummary(
        duty_limit=config.swing_maximum_duty,
        accepted=summary.accepted,
        final_mode=summary.final_mode,
        capture_time_s=capture_s,
        fault_time_s=(rows[fault_indices[0]]["time_s"] if fault_indices else None),
        invalid_pendulum_position_samples=sum(
            not row["pendulum_position_valid"] for row in rows
        ),
        closest_upright_error_deg=math.degrees(
            min(abs(row["upright_error_rad"]) for row in swing)
        ),
        maximum_pendulum_energy_fraction=max(
            row["pendulum_energy_j"] / row["physical_target_energy_j"] for row in swing
        ),
        maximum_total_energy_j=max(row["total_mechanical_energy_j"] for row in swing),
        net_motor_work_j=float(np.sum(power) * dt_s),
        positive_motor_work_j=float(np.sum(np.maximum(power, 0.0)) * dt_s),
        saturation_fraction=float(
            np.mean(
                np.isclose(
                    np.abs(duty),
                    config.swing_maximum_duty,
                    rtol=0.0,
                    atol=1e-12,
                )
            )
        ),
        command_reversals=int(np.count_nonzero(np.diff(active_signs) != 0)),
        pendulum_span_revolutions=float(np.ptp(pendulum) / (2.0 * math.pi)),
        arm_span_revolutions=float(np.ptp(arm) / (2.0 * math.pi)),
        peak_pendulum_speed_rad_s=max(
            abs(row["pendulum_velocity_rad_s"]) for row in swing
        ),
    )


def run_swing_up_diagnostics(config, observer, duty_limits=(0.35, 0.4)):
    """Run comparable duty-limit cases and return summaries plus full traces."""
    plant, _profile_id = load_balance_plant_profile(config.plant_profile_path)
    outputs = []
    for duty_limit in duty_limits:
        candidate = dataclasses.replace(config, swing_maximum_duty=duty_limit)
        summary, result, modes = run_hybrid_evaluation(candidate, observer)
        rows = _controller_trace(candidate, result.records, plant)
        outputs.append((_summarize(candidate, summary, modes, rows), rows))
    return tuple(outputs)


def write_swing_up_diagnostics(output, config, cases):
    """Persist machine-readable traces, a summary, and a comparison plot."""
    from matplotlib import pyplot as plt

    destination = pathlib.Path(output)
    destination.mkdir(parents=True, exist_ok=False)
    summaries = [dataclasses.asdict(summary) for summary, _rows in cases]
    (destination / "summary.json").write_text(
        json.dumps(
            {
                "schema_version": 1,
                "config": dataclasses.asdict(config),
                "cases": summaries,
            },
            indent=2,
            sort_keys=True,
        )
        + "\n",
        encoding="utf-8",
    )
    for summary, rows in cases:
        label = f"duty-{round(100 * summary.duty_limit):02d}pct"
        with (destination / f"{label}.csv").open(
            "w", newline="", encoding="utf-8"
        ) as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)

    figure, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    for summary, rows in cases:
        label = f"{100 * summary.duty_limit:g}%"
        time = np.asarray([row["time_s"] for row in rows])
        energy = np.asarray([row["pendulum_energy_j"] for row in rows])
        target = np.asarray([row["physical_target_energy_j"] for row in rows])
        axes[0].plot(time, energy / target, label=label)
        axes[1].plot(time, [row["applied_duty"] for row in rows], label=label)
        axes[2].plot(
            time, [row["pendulum_velocity_rad_s"] for row in rows], label=label
        )
        axes[3].plot(time, [row["arm_position_rad"] for row in rows], label=label)
    axes[0].axhline(1.0, color="black", linestyle="--", linewidth=0.8)
    axes[0].set_ylabel("pendulum E / E upright")
    axes[1].set_ylabel("applied duty")
    axes[2].set_ylabel("pendulum rate (rad/s)")
    axes[3].set_ylabel("arm angle (rad)")
    axes[3].set_xlabel("time (s)")
    for axis in axes:
        axis.grid(True)
        axis.legend(loc="upper right")
    figure.tight_layout()
    figure.savefig(destination / "comparison.png", dpi=150)
    plt.close(figure)


def main(argv=None):
    """Run the fixed 35%/40% diagnostic comparison from versioned inputs."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=pathlib.Path)
    parser.add_argument("--observer-config", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    arguments = parser.parse_args(argv)
    config = load_hybrid_config(arguments.config)
    observer = load_upright_observer_config(arguments.observer_config)
    cases = run_swing_up_diagnostics(config, observer)
    write_swing_up_diagnostics(arguments.output, config, cases)
    print(
        "OK "
        + " ".join(
            f"duty={case.duty_limit:g}:accepted={case.accepted}"
            for case, _rows in cases
        )
        + f" output={arguments.output}"
    )


if __name__ == "__main__":
    main()
