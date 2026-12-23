"""Tests for strict replay of sensor-only native-estimator captures."""

import json

from pidpendulum.contracts import RawSample, Validity
from pidpendulum.estimator_capture_replay import (
    load_estimator_capture,
    verify_estimator_capture,
)
from pidpendulum.native_controller import NativeNonlinearStateEstimator


def _record(estimator, sample):
    """Build the exact JSON shape emitted by the Blue capture executable."""
    state = estimator.update(sample, 0.005)
    return {
        "type": "estimator_sensor_sample",
        "scheduled_ns": sample.timestamp_ns,
        "raw": {
            "schema_version": sample.schema_version,
            "validity": int(sample.validity),
            "faults": int(sample.faults),
            "sequence": sample.sequence,
            "timestamp_ns": sample.timestamp_ns,
            "arm_encoder_count": sample.arm_encoder_count,
            "pendulum_adc_count": sample.pendulum_adc_count,
            "battery_voltage_v": sample.battery_voltage_v,
        },
        "estimate": {
            "schema_version": state.schema_version,
            "validity": int(state.validity),
            "faults": int(state.faults),
            "sequence": state.sequence,
            "timestamp_ns": state.timestamp_ns,
            "arm_position_rad": state.arm_position_rad,
            "pendulum_position_rad": state.pendulum_position_rad,
            "arm_velocity_rad_s": state.arm_velocity_rad_s,
            "pendulum_velocity_rad_s": state.pendulum_velocity_rad_s,
        },
        "covariance": list(estimator.covariance),
        "pendulum_measurement_accepted": (estimator.last_pendulum_measurement_accepted),
        "rejected_pendulum_measurement_count": (
            estimator.rejected_pendulum_measurement_count
        ),
    }


def test_capture_replays_native_state_covariance_and_innovation_diagnostics(tmp_path):
    """Require strict Python parity for accepted and rejected ADC observations."""
    native = NativeNonlinearStateEstimator()
    records = []
    for sequence, adc in enumerate((3933, 3928, 1500, 3918), start=1):
        sample = RawSample(
            validity=Validity.ARM_ENCODER
            | Validity.PENDULUM_ADC
            | Validity.BATTERY_VOLTAGE,
            sequence=sequence,
            timestamp_ns=sequence * 5_000_000,
            arm_encoder_count=sequence - 1,
            pendulum_adc_count=adc,
            battery_voltage_v=7.4,
        )
        records.append(_record(native, sample))
    capture = tmp_path / "capture.jsonl"
    capture.write_text(
        "".join(json.dumps(record) + "\n" for record in records), encoding="utf-8"
    )
    report = verify_estimator_capture(load_estimator_capture(capture))
    assert report["sample_count"] == 4
    assert report["maximum_position_error_rad"] < 2e-9
    assert report["maximum_velocity_error_rad_s"] < 2e-9
    assert report["maximum_covariance_error"] < 2e-9
    assert report["rejected_pendulum_measurement_count"] == 1
    assert report["rejection_burst_count"] == 1
    assert report["maximum_consecutive_rejections"] == 1
    assert report["pendulum_invalid_sample_count"] == 0
