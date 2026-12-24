"""Check a guided one-direction pendulum rotation capture.

The operator-supplied direction and revolution count provide qualitative truth
that the potentiometer alone cannot provide: unwrapped angle must be monotonic
and finish near the requested multiple of two pi.  This does not measure exact
angle error between landmarks, but it detects direction reversal, branch loss,
and implausible recovery across the electrical gap.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import statistics

from pidpendulum.contracts import Validity
from pidpendulum.estimator_capture_replay import _raw_sample, load_estimator_capture
from pidpendulum.simulator.sensors import NonlinearModelStateEstimator


def replay_with_current_estimator(records):
    """Attach current estimator and cyclic-front-end results to raw records."""
    estimator = NonlinearModelStateEstimator()
    replayed = []
    for record in records:
        state = estimator.update(_raw_sample(record["raw"]), 0.005)
        replayed.append(
            {
                **record,
                "estimate": {
                    "validity": int(state.validity),
                    "pendulum_position_rad": state.pendulum_position_rad,
                    "pendulum_velocity_rad_s": state.pendulum_velocity_rad_s,
                },
                "cyclic_pendulum_position_rad": (
                    estimator.last_pendulum_adc_position_rad
                ),
                "completed_pendulum_adc_wraps": (
                    estimator.completed_pendulum_adc_wrap_count
                ),
                "completed_pendulum_reacquisitions": (
                    estimator.completed_pendulum_reacquisition_count
                ),
            }
        )
    return replayed


def analyze_monotonic_rotation(
    records,
    expected_sign,
    expected_rotations,
    hold_s=3.0,
    monotonic_tolerance_rad=0.03,
    velocity_sign_threshold_rad_s=0.2,
    final_angle_tolerance_rad=0.5,
):
    """Evaluate monotonicity, direction, turn count, and estimator recovery."""
    if expected_sign not in (-1, 1):
        raise ValueError("expected sign must be -1 or +1")
    if expected_rotations < 1 or hold_s <= 0.0:
        raise ValueError("rotation count and hold duration must be positive")
    required = int(Validity.PENDULUM_POSITION | Validity.PENDULUM_VELOCITY)
    start_ns = records[0]["raw"]["timestamp_ns"]
    end_ns = records[-1]["raw"]["timestamp_ns"]
    hold_ns = int(hold_s * 1e9)
    start_hold = [
        row["estimate"]["pendulum_position_rad"]
        for row in records
        if row["raw"]["timestamp_ns"] <= start_ns + hold_ns
        and row["estimate"]["validity"] & required == required
    ]
    end_hold = [
        row["estimate"]["pendulum_position_rad"]
        for row in records
        if row["raw"]["timestamp_ns"] >= end_ns - hold_ns
        and row["estimate"]["validity"] & required == required
    ]
    initial_angle = statistics.median(start_hold) if start_hold else None
    final_angle = statistics.median(end_hold) if end_hold else None
    measured_change = (
        final_angle - initial_angle
        if initial_angle is not None and final_angle is not None
        else None
    )
    expected_change = expected_sign * expected_rotations * 2.0 * math.pi

    movement = [
        row
        for row in records
        if start_ns + hold_ns < row["raw"]["timestamp_ns"] < end_ns - hold_ns
    ]
    valid_movement = [
        row for row in movement if row["estimate"]["validity"] & required == required
    ]
    monotonic_violation_count = 0
    branch_continuity_fault_count = 0
    maximum_opposite_step_rad = 0.0
    maximum_abs_valid_step_rad = 0.0
    for previous, current in zip(valid_movement, valid_movement[1:], strict=False):
        step = (
            current["estimate"]["pendulum_position_rad"]
            - previous["estimate"]["pendulum_position_rad"]
        )
        maximum_abs_valid_step_rad = max(maximum_abs_valid_step_rad, abs(step))
        if abs(step) >= math.pi:
            branch_continuity_fault_count += 1
        signed_step = expected_sign * step
        if signed_step < -monotonic_tolerance_rad:
            monotonic_violation_count += 1
            maximum_opposite_step_rad = max(maximum_opposite_step_rad, -signed_step)

    directional_rates = [
        expected_sign * row["estimate"]["pendulum_velocity_rad_s"]
        for row in valid_movement
        if abs(row["estimate"]["pendulum_velocity_rad_s"])
        >= velocity_sign_threshold_rad_s
    ]
    opposite_rate_count = sum(rate < 0.0 for rate in directional_rates)
    opposite_rate_fraction = (
        opposite_rate_count / len(directional_rates) if directional_rates else 0.0
    )
    invalid_sample_count = len(movement) - len(valid_movement)
    raw_jump_count = sum(
        abs(
            current["raw"]["pendulum_adc_count"] - previous["raw"]["pendulum_adc_count"]
        )
        > 1000
        for previous, current in zip(movement, movement[1:], strict=False)
    )
    completed_reacquisitions = max(
        (row.get("completed_pendulum_reacquisitions", 0) for row in records),
        default=0,
    )
    cyclic_positions = [row.get("cyclic_pendulum_position_rad") for row in movement]
    cyclic_positions = [value for value in cyclic_positions if value is not None]
    cyclic_steps = [
        current - previous
        for previous, current in zip(
            cyclic_positions, cyclic_positions[1:], strict=False
        )
    ]
    cyclic_change = (
        cyclic_positions[-1] - cyclic_positions[0] if cyclic_positions else None
    )
    cyclic_opposite_steps = sum(expected_sign * step < -0.06 for step in cyclic_steps)
    completed_adc_wraps = max(
        (row.get("completed_pendulum_adc_wraps", 0) for row in records), default=0
    )
    final_angle_error = (
        measured_change - expected_change if measured_change is not None else None
    )
    cyclic_evidence_present = bool(cyclic_positions)
    passed = (
        (
            cyclic_evidence_present
            and completed_adc_wraps == expected_rotations
            and abs(cyclic_change - expected_change) <= final_angle_tolerance_rad
            and cyclic_opposite_steps == 0
            and all(abs(step) < math.pi for step in cyclic_steps)
        )
        if cyclic_evidence_present
        else (
            final_angle_error is not None
            and abs(final_angle_error) <= final_angle_tolerance_rad
            and monotonic_violation_count == 0
            and branch_continuity_fault_count == 0
            and opposite_rate_fraction <= 0.01
        )
    )
    return {
        "schema_version": 1,
        "sample_count": len(records),
        "movement_sample_count": len(movement),
        "invalid_movement_sample_count": invalid_sample_count,
        "expected_sign": expected_sign,
        "expected_rotations": expected_rotations,
        "expected_angle_change_rad": expected_change,
        "start_hold_valid": bool(start_hold),
        "end_hold_valid": bool(end_hold),
        "measured_angle_change_rad": measured_change,
        "final_angle_error_rad": final_angle_error,
        "estimated_rotation_count": (
            abs(measured_change) / (2.0 * math.pi)
            if measured_change is not None
            else None
        ),
        "monotonic_violation_count": monotonic_violation_count,
        "maximum_opposite_step_rad": maximum_opposite_step_rad,
        "maximum_abs_valid_step_rad": maximum_abs_valid_step_rad,
        "branch_continuity_fault_count": branch_continuity_fault_count,
        "directional_rate_sample_count": len(directional_rates),
        "opposite_rate_count": opposite_rate_count,
        "opposite_rate_fraction": opposite_rate_fraction,
        "raw_adc_jump_count": raw_jump_count,
        "completed_reacquisition_count": completed_reacquisitions,
        "completed_adc_wrap_count": completed_adc_wraps,
        "cyclic_angle_change_rad": cyclic_change,
        "cyclic_opposite_step_count": cyclic_opposite_steps,
        "cyclic_maximum_abs_step_rad": max(map(abs, cyclic_steps), default=0.0),
        "passed": passed,
    }


def main(argv=None):
    """Load one capture, analyze it, persist optionally, and print JSON."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=pathlib.Path)
    parser.add_argument("--sign", choices=("positive", "negative"), required=True)
    parser.add_argument("--rotations", type=int, required=True)
    parser.add_argument("--hold-seconds", type=float, default=3.0)
    parser.add_argument("--output", type=pathlib.Path)
    arguments = parser.parse_args(argv)
    report = analyze_monotonic_rotation(
        replay_with_current_estimator(load_estimator_capture(arguments.capture)),
        1 if arguments.sign == "positive" else -1,
        arguments.rotations,
        arguments.hold_seconds,
    )
    encoded = json.dumps(report, indent=2, sort_keys=True) + "\n"
    if arguments.output is not None:
        arguments.output.parent.mkdir(parents=True, exist_ok=True)
        arguments.output.write_text(encoded, encoding="utf-8")
    print(encoded, end="")
    return 0 if report["passed"] else 1


if __name__ == "__main__":  # pragma: no cover - exercised through Pixi task
    raise SystemExit(main())
