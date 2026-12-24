"""Validate and replay Blue sensor-only native-estimator captures.

The capture contains raw contracts plus state, covariance, and innovation
diagnostics computed by the ARM-native estimator. Replaying the raw samples
through Python detects parameter, equation, or branch-selection drift.
"""

from __future__ import annotations

import argparse
import json
import pathlib

import numpy as np

from pidpendulum.contracts import Fault, RawSample, Validity
from pidpendulum.simulator.balance_design import load_balance_plant_profile
from pidpendulum.simulator.sensors import NonlinearModelStateEstimator


def load_estimator_capture(path):
    """Load a contiguous, schema-compatible estimator JSON-lines capture."""
    records = [
        json.loads(line)
        for line in pathlib.Path(path).read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    if not records:
        raise ValueError("estimator capture is empty")
    if len(records) < 2:
        raise ValueError("estimator capture requires at least two samples")
    required = {
        "type",
        "scheduled_ns",
        "raw",
        "estimate",
        "covariance",
        "pendulum_measurement_accepted",
        "rejected_pendulum_measurement_count",
    }
    optional_diagnostics = {
        "pendulum_innovation_rad",
        "pendulum_innovation_gate_rad",
        "consecutive_pendulum_rejections",
        "pendulum_prediction_valid",
        "pendulum_reacquisition_progress",
        "completed_pendulum_reacquisitions",
    }
    for index, record in enumerate(records):
        keys = set(record)
        if (
            keys not in (required, required | optional_diagnostics)
            or record["type"] != "estimator_sensor_sample"
        ):
            raise ValueError(f"invalid estimator capture record at index {index}")
        raw = record["raw"]
        if raw["sequence"] != index + 1:
            raise ValueError("estimator capture sequence is not contiguous")
        if not 0 <= raw["pendulum_adc_count"] <= 4095:
            raise ValueError("estimator capture ADC count lies outside 12-bit range")
        if len(record["covariance"]) != 16:
            raise ValueError("estimator covariance must contain 16 values")
    timestamps = np.asarray([record["raw"]["timestamp_ns"] for record in records])
    if np.any(np.diff(timestamps) <= 0):
        raise ValueError("estimator capture timestamps must increase")
    return records


def _raw_sample(values):
    """Convert one validated JSON object into the shared raw contract."""
    return RawSample(
        schema_version=values["schema_version"],
        validity=Validity(values["validity"]),
        faults=Fault(values["faults"]),
        sequence=values["sequence"],
        timestamp_ns=values["timestamp_ns"],
        arm_encoder_count=values["arm_encoder_count"],
        pendulum_adc_count=values["pendulum_adc_count"],
        battery_voltage_v=values["battery_voltage_v"],
    )


def verify_estimator_capture(
    records,
    position_tolerance_rad=1e-4,
    velocity_tolerance_rad_s=2e-2,
    covariance_tolerance=1e-2,
):
    """Replay samples within reviewed ARM-versus-host numerical tolerances."""
    mechanical, _profile_id = load_balance_plant_profile(
        "config/plant/restrained_decay_v1.yaml"
    )
    estimator = NonlinearModelStateEstimator(plant_parameters=mechanical)
    maximum_position_error = 0.0
    maximum_velocity_error = 0.0
    maximum_covariance_error = 0.0
    rejection_burst_count = 0
    current_rejection_run = 0
    maximum_consecutive_rejections = 0
    pendulum_invalid_sample_count = 0
    for index, record in enumerate(records):
        state = estimator.update(_raw_sample(record["raw"]), 0.005)
        native = record["estimate"]
        if (
            native["validity"] != int(state.validity)
            or native["faults"] != int(state.faults)
            or native["sequence"] != state.sequence
            or native["timestamp_ns"] != state.timestamp_ns
        ):
            raise ValueError(f"contract mismatch at estimator sample {index + 1}")
        position_error = np.max(
            np.abs(
                [
                    native["arm_position_rad"] - state.arm_position_rad,
                    native["pendulum_position_rad"] - state.pendulum_position_rad,
                ]
            )
        )
        velocity_error = np.max(
            np.abs(
                [
                    native["arm_velocity_rad_s"] - state.arm_velocity_rad_s,
                    native["pendulum_velocity_rad_s"] - state.pendulum_velocity_rad_s,
                ]
            )
        )
        covariance_error = np.max(
            np.abs(
                np.asarray(record["covariance"]).reshape(4, 4) - estimator.covariance
            )
        )
        maximum_position_error = max(maximum_position_error, float(position_error))
        maximum_velocity_error = max(maximum_velocity_error, float(velocity_error))
        maximum_covariance_error = max(
            maximum_covariance_error, float(covariance_error)
        )
        if record["pendulum_measurement_accepted"] != (
            estimator.last_pendulum_measurement_accepted
        ) or record["rejected_pendulum_measurement_count"] != (
            estimator.rejected_pendulum_measurement_count
        ):
            raise ValueError(f"innovation diagnostic mismatch at sample {index + 1}")
        if record["pendulum_measurement_accepted"]:
            current_rejection_run = 0
        else:
            if current_rejection_run == 0:
                rejection_burst_count += 1
            current_rejection_run += 1
            maximum_consecutive_rejections = max(
                maximum_consecutive_rejections, current_rejection_run
            )
        required_pendulum_validity = (
            Validity.PENDULUM_POSITION | Validity.PENDULUM_VELOCITY
        )
        if state.validity & required_pendulum_validity != required_pendulum_validity:
            pendulum_invalid_sample_count += 1
    if (
        maximum_position_error > position_tolerance_rad
        or maximum_velocity_error > velocity_tolerance_rad_s
        or maximum_covariance_error > covariance_tolerance
    ):
        raise ValueError(
            "native/Python estimator error exceeds tolerance: "
            f"position={maximum_position_error:.3g}, "
            f"velocity={maximum_velocity_error:.3g}, "
            f"covariance={maximum_covariance_error:.3g}"
        )
    return {
        "schema_version": 1,
        "sample_count": len(records),
        "maximum_position_error_rad": maximum_position_error,
        "maximum_velocity_error_rad_s": maximum_velocity_error,
        "maximum_covariance_error": maximum_covariance_error,
        "rejected_pendulum_measurement_count": (
            records[-1]["rejected_pendulum_measurement_count"]
        ),
        "rejection_burst_count": rejection_burst_count,
        "maximum_consecutive_rejections": maximum_consecutive_rejections,
        "pendulum_invalid_sample_count": pendulum_invalid_sample_count,
        "sample_interval_ms": {
            "median": float(
                np.median(
                    np.diff([record["raw"]["timestamp_ns"] for record in records])
                )
                * 1e-6
            ),
            "maximum": float(
                np.max(np.diff([record["raw"]["timestamp_ns"] for record in records]))
                * 1e-6
            ),
        },
    }


def main(argv=None):
    """Validate one capture, replay it, and print a stable JSON summary."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=pathlib.Path)
    arguments = parser.parse_args(argv)
    report = verify_estimator_capture(load_estimator_capture(arguments.capture))
    print(json.dumps(report, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":  # pragma: no cover - exercised through Pixi task
    raise SystemExit(main())
