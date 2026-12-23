"""Python/native parity for nonlinear prediction, gating, and gap reversal."""

import dataclasses

import numpy as np
import pytest
from pidpendulum.contracts import Action, BridgeMode, Validity
from pidpendulum.native_controller import NativeNonlinearStateEstimator
from pidpendulum.simulator.balance_design import load_balance_plant_profile
from pidpendulum.simulator.mechanics import PlantState, ReducedFurutaPlant
from pidpendulum.simulator.motor import QuasiStaticMotor
from pidpendulum.simulator.sensors import (
    NonlinearModelStateEstimator,
    SensorModel,
)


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
            abs=2e-9,
        )
        assert native_estimator.last_pendulum_measurement_accepted == (
            python_estimator.last_pendulum_measurement_accepted
        )
        assert native_estimator.rejected_pendulum_measurement_count == (
            python_estimator.rejected_pendulum_measurement_count
        )
        assert np.asarray(native_estimator.covariance).reshape(4, 4) == pytest.approx(
            python_estimator.covariance, abs=2e-9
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
