"""Replay supervised Blue sensor-runtime logs through the Python estimator."""

from __future__ import annotations

import argparse
import json
import math
import pathlib

import numpy as np

from pidpendulum.contracts import Action, BridgeMode, Fault, RawSample, Validity
from pidpendulum.simulator.balance_design import load_balance_plant_profile
from pidpendulum.simulator.sensors import NonlinearModelStateEstimator


def load_supervised_sensor_log(path):
    """Load one complete sensor-runtime metadata record and telemetry stream."""
    records = [
        json.loads(line)
        for line in pathlib.Path(path).read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    if len(records) < 2:
        raise ValueError("supervised sensor log requires metadata and telemetry")
    metadata = records[0]
    if (
        metadata.get("type") != "metadata"
        or metadata.get("log_schema_version") != 1
        or metadata.get("recipe_id")
        not in {
            "supervised-sensor-estimator-v1",
            "supervised-motor-standby-v1",
            "supervised-motor-excursion-2deg-v1",
            "supervised-motor-excursion-2deg-12p5-v2",
            "supervised-motor-excursion-2deg-15p-v3",
            "supervised-motor-excursion-2deg-full-15p-v4",
            "supervised-motor-excursion-2deg-20p-v5",
            "supervised-motor-excursion-2deg-encoder-anchor-v6",
            "supervised-motor-excursion-2deg-extended-hold-v7",
            "supervised-motor-excursion-2deg-one-count-v8",
            "supervised-coupled-excitation-2p5deg-v9",
            "supervised-coupled-sweep-pos2p5-v1",
            "supervised-coupled-sweep-neg2p5-v1",
            "supervised-coupled-sweep-pos3-v1",
            "supervised-coupled-sweep-neg3-v1",
            "supervised-coupled-sweep-pos4-v1",
            "supervised-coupled-sweep-neg4-v1",
            "supervised-coupled-sweep-pos5-v1",
            "supervised-coupled-sweep-neg5-v1",
            "supervised-coupled-sweep-pos2p5-v2",
            "supervised-coupled-sweep-neg2p5-v2",
            "supervised-coupled-sweep-pos3-v2",
            "supervised-coupled-sweep-neg3-v2",
            "supervised-coupled-sweep-pos4-v2",
            "supervised-coupled-sweep-neg4-v2",
            "supervised-coupled-sweep-pos5-v2",
            "supervised-coupled-sweep-neg5-v2",
            "supervised-coupled-sweep-pos2p5-v3",
            "supervised-coupled-sweep-neg2p5-v3",
            "supervised-coupled-sweep-pos3-v3",
            "supervised-coupled-sweep-neg3-v3",
            "supervised-coupled-sweep-pos4-v3",
            "supervised-coupled-sweep-neg4-v3",
            "supervised-coupled-sweep-pos5-v3",
            "supervised-coupled-sweep-neg5-v3",
        }
    ):
        raise ValueError("incompatible supervised sensor metadata")
    if records[-1].get("type") == "summary":
        if records[-1].get("dropped_records") != 0:
            raise ValueError("supervised sensor log dropped telemetry")
        telemetry = records[1:-1]
    else:
        telemetry = records[1:]
    for index, record in enumerate(telemetry):
        if record.get("type") != "telemetry" or record.get("tick") != index + 1:
            raise ValueError(f"invalid telemetry record at index {index}")
    return metadata, telemetry


def verify_supervised_sensor_log(
    telemetry,
    absolute_tolerance=1e-4,
    maximum_excursion_duty=0.0,
    encoder_anchored_arm=False,
    pendulum_reacquisition_guard_counts=32,
):
    """Verify STANDBY invariants and replay every contiguous armed segment."""
    mechanical, _profile_id = load_balance_plant_profile(
        "config/plant/restrained_decay_v1.yaml"
    )
    estimator = None
    previous_armed = False
    segment_count = 0
    armed_sample_count = 0
    maximum_state_error = 0.0
    motor_intent_violation_count = 0
    drive_sample_count = 0
    peak_applied_duty = 0.0
    maximum_applied_duty_rate_per_s = 0.0
    previous_applied_duty = 0.0
    recipe_complete = False
    recipe_aborted = False
    runtime_fault_sample_count = 0
    initial_arm_count = None
    final_arm_count = None
    peak_arm_displacement_counts = 0
    anchor_zero_count = None
    anchor_previous_count = None
    anchor_filtered_velocity_rad_s = 0.0
    pendulum_valid_sample_count = 0
    pendulum_invalid_sample_count = 0
    pendulum_validity_recovery_count = 0
    previous_pendulum_valid = None
    minimum_pendulum_adc_count = None
    maximum_pendulum_adc_count = None
    pendulum_adc_jump_count = 0
    previous_pendulum_adc_count = None
    for record in telemetry:
        if record.get("faults", 0):
            runtime_fault_sample_count += 1
        safe_standby = (
            record["requested_bridge"] == 0
            and record["requested_duty"] == 0
            and record["applied_bridge"] == 0
            and record["applied_duty"] == 0
        )
        bounded_drive = (
            maximum_excursion_duty > 0.0
            and record["requested_bridge"] in (0, 3)
            and record["applied_bridge"] in (0, 3)
            and abs(record["requested_duty"]) <= maximum_excursion_duty + 1e-12
            and abs(record["applied_duty"]) <= maximum_excursion_duty + 1e-12
        )
        if not safe_standby and not bounded_drive:
            motor_intent_violation_count += 1
        armed = record["runtime_state"] == 2 and record["raw_sequence"] > 0
        if armed and not previous_armed:
            estimator = NonlinearModelStateEstimator(
                plant_parameters=mechanical,
                pendulum_reacquisition_endpoint_guard_counts=(
                    pendulum_reacquisition_guard_counts
                ),
            )
            anchor_zero_count = None
            anchor_previous_count = None
            anchor_filtered_velocity_rad_s = 0.0
            segment_count += 1
        if armed:
            pendulum_valid = (
                record["state_validity"]
                & int(Validity.PENDULUM_POSITION | Validity.PENDULUM_VELOCITY)
            ) == int(Validity.PENDULUM_POSITION | Validity.PENDULUM_VELOCITY)
            if pendulum_valid:
                pendulum_valid_sample_count += 1
                if previous_pendulum_valid is False:
                    pendulum_validity_recovery_count += 1
            else:
                pendulum_invalid_sample_count += 1
            previous_pendulum_valid = pendulum_valid
            adc_count = record["pendulum_adc"]
            minimum_pendulum_adc_count = (
                adc_count
                if minimum_pendulum_adc_count is None
                else min(minimum_pendulum_adc_count, adc_count)
            )
            maximum_pendulum_adc_count = (
                adc_count
                if maximum_pendulum_adc_count is None
                else max(maximum_pendulum_adc_count, adc_count)
            )
            if (
                previous_pendulum_adc_count is not None
                and abs(adc_count - previous_pendulum_adc_count) > 1000
            ):
                pendulum_adc_jump_count += 1
            previous_pendulum_adc_count = adc_count
            if initial_arm_count is None:
                initial_arm_count = record["arm_count"]
            final_arm_count = record["arm_count"]
            peak_arm_displacement_counts = max(
                peak_arm_displacement_counts,
                abs(record["arm_count"] - initial_arm_count),
            )
            sample = RawSample(
                validity=Validity(record["raw_validity"]),
                faults=Fault.NONE,
                sequence=record["raw_sequence"],
                timestamp_ns=record["sample_time_ns"],
                arm_encoder_count=record["arm_count"],
                pendulum_adc_count=record["pendulum_adc"],
                battery_voltage_v=record["battery_v"],
            )
            state = estimator.update(sample, 0.005)
            if "pendulum_innovation_rad" in record:
                diagnostic_pairs = (
                    (
                        estimator.last_pendulum_innovation_rad,
                        record["pendulum_innovation_rad"],
                    ),
                    (
                        estimator.last_pendulum_innovation_gate_rad,
                        record["pendulum_innovation_gate_rad"],
                    ),
                )
                if any(
                    abs(actual - logged) > absolute_tolerance
                    for actual, logged in diagnostic_pairs
                ):
                    raise ValueError(
                        f"estimator diagnostic mismatch at tick {record['tick']}"
                    )
                expected_diagnostics = (
                    estimator.consecutive_pendulum_rejection_count,
                    int(estimator.pendulum_prediction_valid),
                    estimator.pendulum_reacquisition_progress,
                    estimator.completed_pendulum_reacquisition_count,
                )
                logged_diagnostics = (
                    record["consecutive_pendulum_rejections"],
                    record["pendulum_prediction_valid"],
                    record["pendulum_reacquisition_progress"],
                    record["completed_pendulum_reacquisitions"],
                )
                if expected_diagnostics != logged_diagnostics:
                    raise ValueError(
                        f"estimator diagnostic counter mismatch at tick {record['tick']}"
                    )
            replay_arm_position_rad = state.arm_position_rad
            replay_arm_velocity_rad_s = state.arm_velocity_rad_s
            replay_validity = int(state.validity)
            if encoder_anchored_arm:
                if anchor_zero_count is None:
                    anchor_zero_count = sample.arm_encoder_count
                    anchor_previous_count = sample.arm_encoder_count
                    replay_arm_position_rad = 0.0
                    replay_arm_velocity_rad_s = 0.0
                else:
                    radians_per_count = 2.0 * math.pi / 1080.0
                    raw_velocity_rad_s = (
                        (sample.arm_encoder_count - anchor_previous_count)
                        * radians_per_count
                        / 0.005
                    )
                    alpha = 1.0 - math.exp(-2.0 * math.pi * 8.0 * 0.005)
                    anchor_filtered_velocity_rad_s += alpha * (
                        raw_velocity_rad_s - anchor_filtered_velocity_rad_s
                    )
                    anchor_previous_count = sample.arm_encoder_count
                    replay_arm_position_rad = (
                        sample.arm_encoder_count - anchor_zero_count
                    ) * radians_per_count
                    replay_arm_velocity_rad_s = anchor_filtered_velocity_rad_s
                replay_validity |= int(Validity.ARM_POSITION | Validity.ARM_VELOCITY)
            if replay_validity != record["state_validity"]:
                raise ValueError(f"state validity mismatch at tick {record['tick']}")
            error = np.max(
                np.abs(
                    [
                        replay_arm_position_rad - record["arm_position_rad"],
                        replay_arm_velocity_rad_s - record["arm_velocity_rad_s"],
                        state.pendulum_position_rad - record["pendulum_position_rad"],
                        state.pendulum_velocity_rad_s
                        - record["pendulum_velocity_rad_s"],
                    ]
                )
            )
            maximum_state_error = max(maximum_state_error, float(error))
            armed_sample_count += 1
            if record["applied_bridge"] == 3:
                drive_sample_count += 1
            peak_applied_duty = max(
                peak_applied_duty, abs(float(record["applied_duty"]))
            )
            if armed_sample_count > 1:
                # Duty is released by the fixed 200 Hz control scheduler. ADC
                # acquisition timestamps contain Linux/IIO jitter and therefore
                # are not the interval over which the controller slew limiter
                # operates.
                maximum_applied_duty_rate_per_s = max(
                    maximum_applied_duty_rate_per_s,
                    abs(record["applied_duty"] - previous_applied_duty) / 0.005,
                )
            previous_applied_duty = record["applied_duty"]
            recipe_complete |= bool(record.get("recipe_complete", 0))
            recipe_aborted |= bool(record.get("recipe_aborted", 0))
            # Match the live control-loop ordering: the state at release k is
            # estimated first, then the action actually latched for interval
            # [k, k+1) becomes the estimator's input prediction for release
            # k+1.  STANDBY logs cannot expose an omitted action feedback path,
            # so retaining this step is essential for powered-log parity.
            estimator.observe_applied_action(
                Action(
                    bridge_mode=BridgeMode(record["applied_bridge"]),
                    duty=record["applied_duty"],
                )
            )
        else:
            previous_applied_duty = 0.0
        previous_armed = armed
    if motor_intent_violation_count:
        raise ValueError("sensor runtime emitted non-STANDBY motor intent")
    if armed_sample_count == 0:
        raise ValueError("supervised sensor log contains no armed samples")
    if maximum_state_error > absolute_tolerance:
        raise ValueError(
            f"supervised estimator error {maximum_state_error:.3g} exceeds tolerance"
        )
    if maximum_excursion_duty > 0.0:
        if runtime_fault_sample_count:
            raise ValueError("motor excursion log contains runtime faults")
        if drive_sample_count == 0:
            raise ValueError("motor excursion log contains no DRIVE samples")
        if recipe_aborted or not recipe_complete:
            raise ValueError("motor excursion did not complete without abort")
        maximum_allowed_slew = 1.0 if maximum_excursion_duty in {0.15, 0.20} else 0.5
        if maximum_applied_duty_rate_per_s > maximum_allowed_slew + 1e-6:
            raise ValueError("motor excursion exceeded applied duty slew limit")
    return {
        "schema_version": 1,
        "telemetry_record_count": len(telemetry),
        "armed_segment_count": segment_count,
        "armed_sample_count": armed_sample_count,
        "maximum_state_error": maximum_state_error,
        "motor_intent_violation_count": motor_intent_violation_count,
        "drive_sample_count": drive_sample_count,
        "peak_applied_duty": peak_applied_duty,
        "maximum_applied_duty_rate_per_s": maximum_applied_duty_rate_per_s,
        "recipe_complete": recipe_complete,
        "recipe_aborted": recipe_aborted,
        "runtime_fault_sample_count": runtime_fault_sample_count,
        "initial_arm_count": initial_arm_count,
        "final_arm_count": final_arm_count,
        "peak_arm_displacement_counts": peak_arm_displacement_counts,
        "pendulum_valid_sample_count": pendulum_valid_sample_count,
        "pendulum_invalid_sample_count": pendulum_invalid_sample_count,
        "pendulum_validity_recovery_count": pendulum_validity_recovery_count,
        "minimum_pendulum_adc_count": minimum_pendulum_adc_count,
        "maximum_pendulum_adc_count": maximum_pendulum_adc_count,
        "pendulum_adc_jump_count": pendulum_adc_jump_count,
    }


def main(argv=None):
    """Replay one log and print a stable JSON qualification summary."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=pathlib.Path)
    arguments = parser.parse_args(argv)
    _metadata, telemetry = load_supervised_sensor_log(arguments.log)
    report = verify_supervised_sensor_log(
        telemetry,
        maximum_excursion_duty={
            "supervised-motor-excursion-2deg-v1": 0.05,
            "supervised-motor-excursion-2deg-12p5-v2": 0.125,
            "supervised-motor-excursion-2deg-15p-v3": 0.15,
            "supervised-motor-excursion-2deg-full-15p-v4": 0.15,
            "supervised-motor-excursion-2deg-20p-v5": 0.20,
            "supervised-motor-excursion-2deg-encoder-anchor-v6": 0.20,
            "supervised-motor-excursion-2deg-extended-hold-v7": 0.20,
            "supervised-motor-excursion-2deg-one-count-v8": 0.20,
            "supervised-coupled-excitation-2p5deg-v9": 0.20,
            "supervised-coupled-sweep-pos2p5-v1": 0.20,
            "supervised-coupled-sweep-neg2p5-v1": 0.20,
            "supervised-coupled-sweep-pos3-v1": 0.20,
            "supervised-coupled-sweep-neg3-v1": 0.20,
            "supervised-coupled-sweep-pos4-v1": 0.20,
            "supervised-coupled-sweep-neg4-v1": 0.20,
            "supervised-coupled-sweep-pos5-v1": 0.20,
            "supervised-coupled-sweep-neg5-v1": 0.20,
            "supervised-coupled-sweep-pos2p5-v2": 0.20,
            "supervised-coupled-sweep-neg2p5-v2": 0.20,
            "supervised-coupled-sweep-pos3-v2": 0.20,
            "supervised-coupled-sweep-neg3-v2": 0.20,
            "supervised-coupled-sweep-pos4-v2": 0.20,
            "supervised-coupled-sweep-neg4-v2": 0.20,
            "supervised-coupled-sweep-pos5-v2": 0.20,
            "supervised-coupled-sweep-neg5-v2": 0.20,
            "supervised-coupled-sweep-pos2p5-v3": 0.20,
            "supervised-coupled-sweep-neg2p5-v3": 0.20,
            "supervised-coupled-sweep-pos3-v3": 0.20,
            "supervised-coupled-sweep-neg3-v3": 0.20,
            "supervised-coupled-sweep-pos4-v3": 0.20,
            "supervised-coupled-sweep-neg4-v3": 0.20,
            "supervised-coupled-sweep-pos5-v3": 0.20,
            "supervised-coupled-sweep-neg5-v3": 0.20,
        }.get(_metadata["recipe_id"], 0.0),
        encoder_anchored_arm=(
            _metadata["recipe_id"]
            in {
                "supervised-motor-excursion-2deg-encoder-anchor-v6",
                "supervised-motor-excursion-2deg-extended-hold-v7",
                "supervised-motor-excursion-2deg-one-count-v8",
                "supervised-coupled-excitation-2p5deg-v9",
                "supervised-coupled-sweep-pos2p5-v1",
                "supervised-coupled-sweep-neg2p5-v1",
                "supervised-coupled-sweep-pos3-v1",
                "supervised-coupled-sweep-neg3-v1",
                "supervised-coupled-sweep-pos4-v1",
                "supervised-coupled-sweep-neg4-v1",
                "supervised-coupled-sweep-pos5-v1",
                "supervised-coupled-sweep-neg5-v1",
                "supervised-coupled-sweep-pos2p5-v2",
                "supervised-coupled-sweep-neg2p5-v2",
                "supervised-coupled-sweep-pos3-v2",
                "supervised-coupled-sweep-neg3-v2",
                "supervised-coupled-sweep-pos4-v2",
                "supervised-coupled-sweep-neg4-v2",
                "supervised-coupled-sweep-pos5-v2",
                "supervised-coupled-sweep-neg5-v2",
                "supervised-coupled-sweep-pos2p5-v3",
                "supervised-coupled-sweep-neg2p5-v3",
                "supervised-coupled-sweep-pos3-v3",
                "supervised-coupled-sweep-neg3-v3",
                "supervised-coupled-sweep-pos4-v3",
                "supervised-coupled-sweep-neg4-v3",
                "supervised-coupled-sweep-pos5-v3",
                "supervised-coupled-sweep-neg5-v3",
            }
        ),
        pendulum_reacquisition_guard_counts=(
            256
            if _metadata["recipe_id"].startswith("supervised-coupled-sweep-")
            and _metadata["recipe_id"].endswith("-v1")
            else 32
        ),
    )
    print(json.dumps(report, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":  # pragma: no cover - exercised through Pixi task
    raise SystemExit(main())
