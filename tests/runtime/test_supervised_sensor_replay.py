"""Tests for supervised sensor-runtime log replay and STANDBY enforcement."""

import json
import math

import pytest
from pidpendulum.contracts import Action, BridgeMode, RawSample, Validity
from pidpendulum.native_controller import NativeNonlinearStateEstimator
from pidpendulum.supervised_sensor_replay import (
    load_supervised_sensor_log,
    verify_supervised_sensor_log,
)


def test_supervised_sensor_log_replays_armed_state_and_standby(tmp_path):
    """Accept exact native state while rejecting no safe lifecycle records."""
    native = NativeNonlinearStateEstimator()
    sample = RawSample(
        validity=Validity.ARM_ENCODER
        | Validity.PENDULUM_ADC
        | Validity.BATTERY_VOLTAGE,
        sequence=1,
        timestamp_ns=5_000_000,
        arm_encoder_count=0,
        pendulum_adc_count=3933,
        battery_voltage_v=7.4,
    )
    state = native.update(sample, 0.005)
    metadata = {
        "type": "metadata",
        "log_schema_version": 1,
        "contract_schema_version": 2,
        "recipe_id": "supervised-sensor-estimator-v1",
        "timebase": "CLOCK_MONOTONIC",
    }
    telemetry = {
        "type": "telemetry",
        "tick": 1,
        "runtime_state": 2,
        "raw_sequence": 1,
        "raw_validity": int(sample.validity),
        "sample_time_ns": sample.timestamp_ns,
        "arm_count": sample.arm_encoder_count,
        "pendulum_adc": sample.pendulum_adc_count,
        "battery_v": sample.battery_voltage_v,
        "state_validity": int(state.validity),
        "pendulum_innovation_rad": native.last_pendulum_innovation_rad,
        "pendulum_innovation_gate_rad": native.last_pendulum_innovation_gate_rad,
        "consecutive_pendulum_rejections": (
            native.consecutive_pendulum_rejection_count
        ),
        "pendulum_prediction_valid": int(native.pendulum_prediction_valid),
        "pendulum_reacquisition_progress": native.pendulum_reacquisition_progress,
        "completed_pendulum_reacquisitions": (
            native.completed_pendulum_reacquisition_count
        ),
        "arm_position_rad": state.arm_position_rad,
        "arm_velocity_rad_s": state.arm_velocity_rad_s,
        "pendulum_position_rad": state.pendulum_position_rad,
        "pendulum_velocity_rad_s": state.pendulum_velocity_rad_s,
        "requested_bridge": 0,
        "requested_duty": 0,
        "applied_bridge": 0,
        "applied_duty": 0,
    }
    path = tmp_path / "sensor.jsonl"
    path.write_text(
        json.dumps(metadata) + "\n" + json.dumps(telemetry) + "\n",
        encoding="utf-8",
    )
    _metadata, loaded = load_supervised_sensor_log(path)
    report = verify_supervised_sensor_log(loaded)
    assert report["armed_segment_count"] == 1
    assert report["armed_sample_count"] == 1
    assert report["maximum_state_error"] < 2e-9
    assert report["motor_intent_violation_count"] == 0
    assert report["peak_arm_displacement_counts"] == 0
    assert report["pendulum_valid_sample_count"] == 1
    assert report["pendulum_invalid_sample_count"] == 0
    assert report["pendulum_validity_recovery_count"] == 0
    assert report["minimum_pendulum_adc_count"] == 3933
    assert report["maximum_pendulum_adc_count"] == 3933
    assert report["pendulum_adc_jump_count"] == 0


def test_supervised_excursion_log_accepts_only_bounded_completed_drive():
    """Replay applied DRIVE into the estimator while enforcing its bounds."""
    native = NativeNonlinearStateEstimator()
    sample = RawSample(
        validity=Validity.ARM_ENCODER
        | Validity.PENDULUM_ADC
        | Validity.BATTERY_VOLTAGE,
        sequence=1,
        timestamp_ns=5_000_000,
        pendulum_adc_count=3933,
        battery_voltage_v=7.4,
    )
    state = native.update(sample, 0.005)
    action = Action(bridge_mode=BridgeMode.DRIVE, duty=0.001)
    native.observe_applied_action(action)
    next_sample = RawSample(
        validity=sample.validity,
        sequence=2,
        timestamp_ns=10_000_000,
        pendulum_adc_count=3933,
        battery_voltage_v=7.4,
    )
    next_state = native.update(next_sample, 0.005)
    telemetry = {
        "type": "telemetry",
        "tick": 1,
        "runtime_state": 2,
        "raw_sequence": 1,
        "raw_validity": int(sample.validity),
        "sample_time_ns": sample.timestamp_ns,
        "arm_count": 0,
        "pendulum_adc": sample.pendulum_adc_count,
        "battery_v": sample.battery_voltage_v,
        "state_validity": int(state.validity),
        "arm_position_rad": state.arm_position_rad,
        "arm_velocity_rad_s": state.arm_velocity_rad_s,
        "pendulum_position_rad": state.pendulum_position_rad,
        "pendulum_velocity_rad_s": state.pendulum_velocity_rad_s,
        "requested_bridge": 3,
        "requested_duty": 0.001,
        "applied_bridge": 3,
        "applied_duty": 0.001,
        "recipe_complete": 0,
        "recipe_aborted": 0,
    }
    next_telemetry = {
        **telemetry,
        "tick": 2,
        "raw_sequence": next_sample.sequence,
        "sample_time_ns": next_sample.timestamp_ns,
        "state_validity": int(next_state.validity),
        "arm_position_rad": next_state.arm_position_rad,
        "arm_velocity_rad_s": next_state.arm_velocity_rad_s,
        "pendulum_position_rad": next_state.pendulum_position_rad,
        "pendulum_velocity_rad_s": next_state.pendulum_velocity_rad_s,
        "recipe_complete": 1,
    }
    report = verify_supervised_sensor_log(
        [telemetry, next_telemetry], maximum_excursion_duty=0.05
    )
    assert report["drive_sample_count"] == 2
    assert report["peak_applied_duty"] == 0.001
    assert report["recipe_complete"]
    assert not report["recipe_aborted"]
    assert report["runtime_fault_sample_count"] == 0
    assert report["initial_arm_count"] == 0
    assert report["final_arm_count"] == 0


def test_encoder_anchored_replay_uses_counts_instead_of_model_prediction():
    """Reproduce native E1-relative position and filtered count velocity."""
    native = NativeNonlinearStateEstimator()
    samples = [
        RawSample(
            validity=Validity.ARM_ENCODER
            | Validity.PENDULUM_ADC
            | Validity.BATTERY_VOLTAGE,
            sequence=sequence,
            timestamp_ns=sequence * 5_000_000,
            arm_encoder_count=count,
            pendulum_adc_count=3933,
            battery_voltage_v=7.4,
        )
        for sequence, count in ((1, 100), (2, 102))
    ]
    nonlinear_states = [native.update(samples[0], 0.005)]
    native.observe_applied_action(Action(bridge_mode=BridgeMode.DRIVE, duty=0.2))
    nonlinear_states.append(native.update(samples[1], 0.005))
    radians_per_count = 2.0 * math.pi / 1080.0
    alpha = 1.0 - math.exp(-2.0 * math.pi * 8.0 * 0.005)
    anchored_arm = (
        (0.0, 0.0),
        (2.0 * radians_per_count, alpha * 2.0 * radians_per_count / 0.005),
    )
    telemetry = []
    for index, (sample, state, arm) in enumerate(
        zip(samples, nonlinear_states, anchored_arm, strict=True), start=1
    ):
        telemetry.append(
            {
                "type": "telemetry",
                "tick": index,
                "runtime_state": 2,
                "raw_sequence": sample.sequence,
                "raw_validity": int(sample.validity),
                "sample_time_ns": sample.timestamp_ns,
                "arm_count": sample.arm_encoder_count,
                "pendulum_adc": sample.pendulum_adc_count,
                "battery_v": sample.battery_voltage_v,
                "state_validity": int(
                    state.validity | Validity.ARM_POSITION | Validity.ARM_VELOCITY
                ),
                "arm_position_rad": arm[0],
                "arm_velocity_rad_s": arm[1],
                "pendulum_position_rad": state.pendulum_position_rad,
                "pendulum_velocity_rad_s": state.pendulum_velocity_rad_s,
                "requested_bridge": 3,
                "requested_duty": 0.2,
                "applied_bridge": 3,
                "applied_duty": 0.2,
                "recipe_complete": int(index == 2),
                "recipe_aborted": 0,
            }
        )
    report = verify_supervised_sensor_log(
        telemetry, maximum_excursion_duty=0.2, encoder_anchored_arm=True
    )
    assert report["peak_arm_displacement_counts"] == 2
    assert report["maximum_state_error"] < 2e-9


def test_excursion_replay_rejects_fault_after_reported_completion():
    """Do not let an earlier completion flag hide a later runtime fault."""
    native = NativeNonlinearStateEstimator()
    sample = RawSample(
        validity=Validity.ARM_ENCODER
        | Validity.PENDULUM_ADC
        | Validity.BATTERY_VOLTAGE,
        sequence=1,
        timestamp_ns=5_000_000,
        pendulum_adc_count=3933,
        battery_voltage_v=7.4,
    )
    state = native.update(sample, 0.005)
    telemetry = {
        "type": "telemetry",
        "tick": 1,
        "runtime_state": 2,
        "faults": 4,
        "raw_sequence": 1,
        "raw_validity": int(sample.validity),
        "sample_time_ns": sample.timestamp_ns,
        "arm_count": 0,
        "pendulum_adc": sample.pendulum_adc_count,
        "battery_v": sample.battery_voltage_v,
        "state_validity": int(state.validity),
        "arm_position_rad": state.arm_position_rad,
        "arm_velocity_rad_s": state.arm_velocity_rad_s,
        "pendulum_position_rad": state.pendulum_position_rad,
        "pendulum_velocity_rad_s": state.pendulum_velocity_rad_s,
        "requested_bridge": 0,
        "requested_duty": 0.0,
        "applied_bridge": 0,
        "applied_duty": 0.0,
        "recipe_complete": 1,
        "recipe_aborted": 0,
    }
    with pytest.raises(ValueError, match="runtime faults"):
        verify_supervised_sensor_log([telemetry], maximum_excursion_duty=0.2)
