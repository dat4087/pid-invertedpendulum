"""Python/native parity for nonlinear prediction, gating, and gap reversal."""

import dataclasses
import math

import numpy as np
import pytest
from pidpendulum.contracts import Action, BridgeMode, RawSample, Validity
from pidpendulum.native_controller import NativeNonlinearStateEstimator
from pidpendulum.simulator.balance_design import load_balance_plant_profile
from pidpendulum.simulator.mechanics import PlantState, ReducedFurutaPlant
from pidpendulum.simulator.motor import QuasiStaticMotor
from pidpendulum.simulator.sensors import (
    NonlinearModelStateEstimator,
    SensorModel,
)


@pytest.mark.parametrize("direction", (-1, 1))
def test_native_cyclic_front_end_matches_python_at_nominal_peak_rate(direction):
    """Require native/Python wrap parity at a 26.5 rad/s gap traversal."""
    sensors = SensorModel()
    python_estimator = NonlinearModelStateEstimator()
    native_estimator = NativeNonlinearStateEstimator()
    speed_rad_s = 26.5
    dt_s = 0.005
    sample_count = math.ceil((2.0 * math.pi + 0.5) / (speed_rad_s * dt_s))
    for index in range(sample_count):
        angle = direction * speed_rad_s * index * dt_s
        sample = dataclasses.replace(
            sensors.sample(
                PlantState(
                    pendulum_position_rad=angle,
                    pendulum_velocity_rad_s=direction * speed_rad_s,
                ),
                index + 1,
                index * 5_000_000,
                7.4,
            ),
            validity=Validity.ARM_ENCODER
            | Validity.PENDULUM_ADC
            | Validity.BATTERY_VOLTAGE,
        )
        python_estimator.update(sample, dt_s)
        native_estimator.update(sample, dt_s)
    assert python_estimator.completed_pendulum_adc_wrap_count == 1
    assert native_estimator.completed_pendulum_adc_wrap_count == 1


def test_native_nonlinear_estimator_matches_python_through_forced_gap_reversal():
    """Require tick-level parity with floating readings and an unmodeled reversal."""
    mechanical, _profile_id = load_balance_plant_profile(
        "config/plant/restrained_decay_v1.yaml"
    )
    sensors = SensorModel()
    plant = ReducedFurutaPlant(
        parameters=mechanical,
        initial_state=PlantState(
            pendulum_position_rad=-0.15,
            pendulum_velocity_rad_s=-3.5,
        ),
    )
    python_estimator = NonlinearModelStateEstimator(
        sensor_parameters=sensors.parameters,
        plant_parameters=mechanical,
    )
    native_estimator = NativeNonlinearStateEstimator()
    gap_samples = 0
    reversal_applied = False
    for index in range(180):
        sample = sensors.sample(plant.state, index + 1, index * 5_000_000, 7.4)
        raw_was_valid = bool(sample.validity & Validity.PENDULUM_ADC)
        # Match Blue semantics: a successful ADC conversion is flagged even
        # when the physical wiper is floating over the electrical track gap.
        sample = dataclasses.replace(
            sample, validity=sample.validity | Validity.PENDULUM_ADC
        )
        python_state = python_estimator.update(sample, 0.005)
        native_state = native_estimator.update(sample, 0.005)
        assert native_state.validity == python_state.validity
        assert native_state.faults == python_state.faults
        assert native_state.sequence == python_state.sequence
        assert native_state.timestamp_ns == python_state.timestamp_ns
        assert (
            native_state.arm_position_rad,
            native_state.pendulum_position_rad,
            native_state.arm_velocity_rad_s,
            native_state.pendulum_velocity_rad_s,
        ) == pytest.approx(
            (
                python_state.arm_position_rad,
                python_state.pendulum_position_rad,
                python_state.arm_velocity_rad_s,
                python_state.pendulum_velocity_rad_s,
            ),
            abs=2e-8,
        )
        assert native_estimator.last_pendulum_measurement_accepted == (
            python_estimator.last_pendulum_measurement_accepted
        )
        assert native_estimator.rejected_pendulum_measurement_count == (
            python_estimator.rejected_pendulum_measurement_count
        )
        assert native_estimator.consecutive_pendulum_rejection_count == (
            python_estimator.consecutive_pendulum_rejection_count
        )
        assert native_estimator.pendulum_prediction_valid == (
            python_estimator.pendulum_prediction_valid
        )
        assert np.asarray(native_estimator.covariance).reshape(4, 4) == pytest.approx(
            python_estimator.covariance, abs=5e-8
        )
        if not raw_was_valid:
            gap_samples += 1
            if gap_samples == 5:
                plant.state = dataclasses.replace(
                    plant.state,
                    pendulum_velocity_rad_s=-plant.state.pendulum_velocity_rad_s,
                )
                reversal_applied = True
        plant.step_rk4(0.005, lambda _arm_rate: 0.0)
    assert reversal_applied
    assert python_estimator.rejected_pendulum_measurement_count > 0


def test_native_nonlinear_estimator_matches_python_with_applied_drive_action():
    """Require parity while the same changing motor action drives both models."""
    mechanical, _profile_id = load_balance_plant_profile(
        "config/plant/restrained_decay_v1.yaml"
    )
    sensors = SensorModel()
    motor = QuasiStaticMotor()
    plant = ReducedFurutaPlant(parameters=mechanical)
    python_estimator = NonlinearModelStateEstimator(
        sensor_parameters=sensors.parameters,
        plant_parameters=mechanical,
    )
    native_estimator = NativeNonlinearStateEstimator()

    for index in range(160):
        sample = sensors.sample(plant.state, index + 1, index * 5_000_000, 7.4)
        python_state = python_estimator.update(sample, 0.005)
        native_state = native_estimator.update(sample, 0.005)
        assert native_state.validity == python_state.validity
        assert native_state.faults == python_state.faults
        assert native_estimator.state == pytest.approx(
            (
                python_state.arm_position_rad,
                python_state.pendulum_position_rad,
                python_state.arm_velocity_rad_s,
                python_state.pendulum_velocity_rad_s,
            ),
            abs=2e-9,
        )
        assert np.asarray(native_estimator.covariance).reshape(4, 4) == pytest.approx(
            python_estimator.covariance, abs=2e-9
        )

        # Change polarity during the run so parity covers both acceleration and
        # reversal. The action is latched after this observation and therefore
        # predicts the same physical interval advanced immediately below.
        duty = 0.08 if index < 80 else -0.06
        action = Action(bridge_mode=BridgeMode.DRIVE, duty=duty)
        python_estimator.observe_applied_action(action)
        native_estimator.observe_applied_action(action)
        plant.step_rk4(
            0.005,
            lambda arm_rate, applied=action: (
                motor.evaluate(applied, arm_rate).arm_torque_n_m
            ),
        )


def test_native_nonlinear_estimator_matches_python_with_measured_jittered_intervals():
    """Require callers to provide the timestamp-derived interval to native code."""
    mechanical, _profile_id = load_balance_plant_profile(
        "config/plant/restrained_decay_v1.yaml"
    )
    python_estimator = NonlinearModelStateEstimator(plant_parameters=mechanical)
    native_estimator = NativeNonlinearStateEstimator()
    sensors = SensorModel()
    timestamps_ns = (5_000_000, 9_700_000, 15_300_000, 20_100_000, 30_100_000)
    previous_ns = None
    for sequence, timestamp_ns in enumerate(timestamps_ns, start=1):
        dt_s = 0.005 if previous_ns is None else (timestamp_ns - previous_ns) * 1e-9
        sample = dataclasses.replace(
            sensors.sample(PlantState(), sequence, timestamp_ns, 7.4),
            validity=Validity.ARM_ENCODER
            | Validity.PENDULUM_ADC
            | Validity.BATTERY_VOLTAGE,
        )
        python_state = python_estimator.update(sample, dt_s)
        native_estimator.update(sample, dt_s)
        assert native_estimator.state == pytest.approx(
            (
                python_state.arm_position_rad,
                python_state.pendulum_position_rad,
                python_state.arm_velocity_rad_s,
                python_state.pendulum_velocity_rad_s,
            ),
            abs=2e-9,
        )
        assert np.asarray(native_estimator.covariance).reshape(4, 4) == pytest.approx(
            python_estimator.covariance, abs=2e-9
        )
        previous_ns = timestamp_ns


def test_native_nonlinear_estimator_matches_python_invalidation_and_reacquisition():
    """Require native parity for rejection timeout and guarded state reset."""
    mechanical, _profile_id = load_balance_plant_profile(
        "config/plant/restrained_decay_v1.yaml"
    )
    python_estimator = NonlinearModelStateEstimator(plant_parameters=mechanical)
    native_estimator = NativeNonlinearStateEstimator()
    adc_sequence = [3933] + [2000] * 20 + [3933] * 6
    for sequence, adc_count in enumerate(adc_sequence, start=1):
        sample = RawSample(
            validity=Validity.ARM_ENCODER | Validity.PENDULUM_ADC,
            sequence=sequence,
            timestamp_ns=sequence * 5_000_000,
            pendulum_adc_count=adc_count,
        )
        python_state = python_estimator.update(sample, 0.005)
        native_state = native_estimator.update(sample, 0.005)
        assert native_state.validity == python_state.validity
        assert native_estimator.state == pytest.approx(
            (
                python_state.arm_position_rad,
                python_state.pendulum_position_rad,
                python_state.arm_velocity_rad_s,
                python_state.pendulum_velocity_rad_s,
            ),
            abs=2e-9,
        )
        assert native_estimator.consecutive_pendulum_rejection_count == (
            python_estimator.consecutive_pendulum_rejection_count
        )
        assert native_estimator.pendulum_prediction_valid == (
            python_estimator.pendulum_prediction_valid
        )
    assert python_estimator.last_pendulum_measurement_accepted
    assert python_estimator.pendulum_prediction_valid


def test_native_estimator_reacquires_from_stable_upper_track_counts():
    """Cover the measured downward region formerly excluded by a broad guard."""
    mechanical, _profile_id = load_balance_plant_profile(
        "config/plant/restrained_decay_v1.yaml"
    )
    python_estimator = NonlinearModelStateEstimator(plant_parameters=mechanical)
    native_estimator = NativeNonlinearStateEstimator()
    adc_sequence = [3933] + [2000] * 20 + [3933] * 6
    for sequence, adc_count in enumerate(adc_sequence, start=1):
        sample = RawSample(
            validity=Validity.ARM_ENCODER | Validity.PENDULUM_ADC,
            sequence=sequence,
            timestamp_ns=sequence * 5_000_000,
            pendulum_adc_count=adc_count,
        )
        python_state = python_estimator.update(sample, 0.005)
        native_state = native_estimator.update(sample, 0.005)
        assert native_state.validity == python_state.validity
        assert native_estimator.pendulum_prediction_valid == (
            python_estimator.pendulum_prediction_valid
        )
    assert python_estimator.last_pendulum_measurement_accepted
    assert python_estimator.pendulum_prediction_valid
