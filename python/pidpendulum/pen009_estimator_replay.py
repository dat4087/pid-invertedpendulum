"""Replay the current deployable estimator over historical PEN-009 evidence.

The raw capture has no independent physical-angle reference.  This tool can
therefore audit rejection, invalidation, reacquisition, and branch continuity,
but it deliberately does not claim that the recovered absolute revolution is
physically correct after an unobserved reversal inside the sensor gap.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib

from pidpendulum.contracts import RawSample, Validity
from pidpendulum.native_controller import NativeNonlinearStateEstimator
from pidpendulum.pen009_analysis import load_pen009_capture


def _sample(record):
    """Convert one validated gap record to the shared raw-sample contract."""
    return RawSample(
        validity=(
            Validity.ARM_ENCODER | Validity.PENDULUM_ADC | Validity.BATTERY_VOLTAGE
        ),
        sequence=record["sequence"],
        timestamp_ns=record["acquired_ns"],
        arm_encoder_count=record["arm_count"],
        pendulum_adc_count=record["pendulum_adc"],
        battery_voltage_v=record["battery_v"],
    )


def replay_pen009_capture(records, maximum_plausible_rate_rad_s=15.0):
    """Audit current native estimator decisions over one immutable raw trace."""
    estimator = NativeNonlinearStateEstimator()
    required = Validity.PENDULUM_POSITION | Validity.PENDULUM_VELOCITY
    rejected_sample_count = 0
    maximum_consecutive_rejections = 0
    invalid_sample_count = 0
    maximum_reacquisition_progress = 0
    invalid_intervals = []
    open_interval = None
    previous_valid_state = None
    previous_valid_sequence = None
    maximum_adjacent_valid_step_rad = 0.0

    for record in records:
        state = estimator.update(_sample(record), 0.005)
        valid = state.validity & required == required
        rejected_sample_count += not estimator.last_pendulum_measurement_accepted
        maximum_consecutive_rejections = max(
            maximum_consecutive_rejections,
            estimator.consecutive_pendulum_rejection_count,
        )
        maximum_reacquisition_progress = max(
            maximum_reacquisition_progress,
            estimator.pendulum_reacquisition_progress,
        )
        if not valid:
            invalid_sample_count += 1
            if open_interval is None:
                open_interval = {
                    "first_invalid_sequence": record["sequence"],
                    "first_invalid_time_ns": record["acquired_ns"],
                    "last_valid_sequence_before": previous_valid_sequence,
                    "position_before_rad": (
                        previous_valid_state.pendulum_position_rad
                        if previous_valid_state is not None
                        else None
                    ),
                    "completed_reacquisitions_before": (
                        estimator.completed_pendulum_reacquisition_count
                    ),
                }
            continue

        if open_interval is not None:
            before = open_interval["position_before_rad"]
            displacement = (
                state.pendulum_position_rad - before if before is not None else None
            )
            open_interval.update(
                {
                    "first_valid_sequence_after": record["sequence"],
                    "first_valid_time_ns": record["acquired_ns"],
                    "invalid_sample_count": (
                        record["sequence"] - open_interval["first_invalid_sequence"]
                    ),
                    "invalid_duration_s": (
                        record["acquired_ns"] - open_interval["first_invalid_time_ns"]
                    )
                    * 1e-9,
                    "position_after_rad": state.pendulum_position_rad,
                    "position_change_rad": displacement,
                    "recovered_velocity_rad_s": state.pendulum_velocity_rad_s,
                    "completed_reacquisition": (
                        estimator.completed_pendulum_reacquisition_count
                        > open_interval["completed_reacquisitions_before"]
                    ),
                    # A nearest-branch recovery cannot jump by pi or more. Such
                    # a jump would be a strong internal branch-continuity fault,
                    # even though smaller errors still need external truth.
                    "branch_continuity_fault": (
                        displacement is not None and abs(displacement) >= math.pi
                    ),
                }
            )
            invalid_intervals.append(open_interval)
            open_interval = None

        if (
            previous_valid_state is not None
            and previous_valid_sequence + 1 == record["sequence"]
        ):
            maximum_adjacent_valid_step_rad = max(
                maximum_adjacent_valid_step_rad,
                abs(
                    state.pendulum_position_rad
                    - previous_valid_state.pendulum_position_rad
                ),
            )
        previous_valid_state = state
        previous_valid_sequence = record["sequence"]

    if open_interval is not None:
        open_interval["unfinished_at_end"] = True
        invalid_intervals.append(open_interval)

    completed = estimator.completed_pendulum_reacquisition_count
    recovery_changes = [
        abs(interval["position_change_rad"])
        for interval in invalid_intervals
        if interval.get("position_change_rad") is not None
    ]
    recovered_rates = [
        abs(interval["recovered_velocity_rad_s"])
        for interval in invalid_intervals
        if "recovered_velocity_rad_s" in interval
    ]
    return {
        "schema_version": 1,
        "sample_count": len(records),
        "rejected_sample_count": rejected_sample_count,
        "maximum_consecutive_rejections": maximum_consecutive_rejections,
        "invalid_sample_count": invalid_sample_count,
        "invalid_interval_count": len(invalid_intervals),
        "completed_reacquisition_count": completed,
        "maximum_reacquisition_progress": maximum_reacquisition_progress,
        "maximum_adjacent_valid_step_rad": maximum_adjacent_valid_step_rad,
        "maximum_recovery_position_change_rad": (
            max(recovery_changes) if recovery_changes else 0.0
        ),
        "maximum_abs_recovered_velocity_rad_s": (
            max(recovered_rates) if recovered_rates else 0.0
        ),
        "recovered_velocity_limit_rad_s": maximum_plausible_rate_rad_s,
        "recovered_velocity_limit_exceedance_count": sum(
            rate > maximum_plausible_rate_rad_s for rate in recovered_rates
        ),
        "branch_continuity_fault_count": sum(
            bool(interval.get("branch_continuity_fault"))
            for interval in invalid_intervals
        ),
        "invalid_intervals": invalid_intervals,
        "evidence_limit": (
            "No independent angle reference was recorded; zero internal branch "
            "faults and bounded recovered rate do not prove the recovered "
            "absolute revolution."
        ),
    }


def main(argv=None):
    """Replay one or more captures and optionally persist the combined report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures", nargs="+", type=pathlib.Path)
    parser.add_argument("--output", type=pathlib.Path)
    arguments = parser.parse_args(argv)
    report = {
        "schema_version": 1,
        "captures": [
            {
                "path": str(path),
                **replay_pen009_capture(load_pen009_capture(path)),
            }
            for path in arguments.captures
        ],
    }
    encoded = json.dumps(report, indent=2, sort_keys=True) + "\n"
    if arguments.output is not None:
        arguments.output.parent.mkdir(parents=True, exist_ok=True)
        arguments.output.write_text(encoded, encoding="utf-8")
    print(encoded, end="")
    return 0


if __name__ == "__main__":  # pragma: no cover - exercised through Pixi task
    raise SystemExit(main())
