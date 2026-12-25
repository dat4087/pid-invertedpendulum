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


def test_native_estimator_reanchors_from_coherent_central_track_disagreement():
    """Recover a measured reversal before prediction timeout loses state.

    The powered 2026-12-24 swing-up trace exposed this failure mode: central
    ADC readings coherently reversed while the imperfect plant model predicted
    continued motion.  Waiting for 20 rejected samples made the runtime abort
    before its existing six-sample reacquisition test could run.
    """
    mechanical, _profile_id = load_balance_plant_profile(
        "config/plant/restrained_decay_v1.yaml"
    )
    python_estimator = NonlinearModelStateEstimator(plant_parameters=mechanical)
    native_estimator = NativeNonlinearStateEstimator()
    # The 233-count displacement is outside the 0.15-rad innovation floor but
    # inside the bounded 0.5-rad reacquisition neighborhood. Small subsequent
    # changes represent coherent, nearly stationary central-track motion.
    adc_sequence = [3933, 3700, 3698, 3697, 3699, 3696, 3695]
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

    assert python_estimator.last_pendulum_measurement_accepted
    assert python_estimator.pendulum_prediction_valid
    assert python_estimator.completed_pendulum_reacquisition_count == 1
    assert python_estimator.consecutive_pendulum_rejection_count == 0
    assert native_estimator.completed_pendulum_reacquisition_count == 1


def test_native_endpoint_reanchor_matches_first_powered_departure_trace():
    """Reanchor rate from coherent rail departure before central-track faulting."""
    mechanical, _profile_id = load_balance_plant_profile(
        "config/plant/restrained_decay_v1.yaml"
    )
    python_estimator = NonlinearModelStateEstimator(plant_parameters=mechanical)
    native_estimator = NativeNonlinearStateEstimator()
    # This ADC sequence is the complete armed trace from the first automated
    # powered repeat. It approaches the high rail, reverses there, and departs
    # toward the central track much more slowly than open-loop prediction.
    adc_sequence = [
        3940,
        3940,
        3940,
        3940,
        3943,
        3941,
        3940,
        3943,
        3942,
        3943,
        3944,
        3945,
        3945,
        3947,
        3947,
        3948,
        3949,
        3952,
        3953,
        3954,
        3956,
        3957,
        3960,
        3954,
        3966,
        3969,
        3972,
        3975,
        3977,
        3981,
        3985,
        3987,
        3988,
        3993,
        3995,
        3998,
        4002,
        4005,
        4013,
        4013,
        4013,
        4017,
        4014,
        4020,
        4022,
        4025,
        4006,
        4026,
        4028,
        4025,
        4030,
        4030,
        4030,
        4031,
        4029,
        4032,
        4030,
        4030,
        4030,
        4029,
        4015,
        4022,
        4025,
        4022,
        4019,
        4019,
        4004,
        4013,
        4007,
        4004,
        3995,
        3995,
        3984,
        3960,
        3978,
        3975,
        3956,
        3950,
        3946,
        3938,
        3929,
        3921,
        3912,
        3902,
        3894,
        3884,
        3877,
        3868,
        3859,
        3830,
        3827,
        3834,
        3822,
        3821,
        3813,
        3809,
        3803,
        3707,
        3794,
        3790,
        3785,
        3780,
        3774,
        3773,
        3772,
        3769,
        3768,
        3755,
        3766,
    ]
    maximum_rejections = 0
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
        assert native_state.pendulum_position_rad == pytest.approx(
            python_state.pendulum_position_rad, abs=2e-8
        )
        assert native_state.pendulum_velocity_rad_s == pytest.approx(
            python_state.pendulum_velocity_rad_s, abs=2e-8
        )
        assert native_estimator.consecutive_pendulum_rejection_count == (
            python_estimator.consecutive_pendulum_rejection_count
        )
        maximum_rejections = max(
            maximum_rejections,
            python_estimator.consecutive_pendulum_rejection_count,
        )
        if sequence == 1:
            duty = 0.05
        elif sequence == 2:
            duty = 0.05985399558886011
        elif sequence == 3:
            duty = 0.10985399558886011
        elif sequence == 4:
            duty = 0.1598539955888601
        elif sequence == 47 or sequence == 60:
            duty = 0.15
        elif sequence <= 59:
            duty = 0.2
        elif sequence <= 66:
            duty = 0.1 - 0.05 * (sequence - 61)
        else:
            duty = -0.2
        drive = Action(bridge_mode=BridgeMode.DRIVE, duty=duty)
        python_estimator.observe_applied_action(drive)
        native_estimator.observe_applied_action(drive)
    # The wider empirically qualified innovation floor may keep this trace
    # continuously valid, avoiding the reacquisition that the older 0.03 rad
    # floor required. Native and Python must make the same lifecycle decision.
    assert native_estimator.completed_pendulum_reacquisition_count == (
        python_estimator.completed_pendulum_reacquisition_count
    )
    assert python_estimator.pendulum_prediction_valid
    # This compact fixture omits the captured arm motion, so its later model
    # residual is larger than exact full-log replay. It must nevertheless stay
    # below the 20-sample invalidation boundary after the endpoint reanchor.
    assert maximum_rejections < 20
