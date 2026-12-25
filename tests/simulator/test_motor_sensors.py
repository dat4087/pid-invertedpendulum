"""Motor electrical relationships, bridge modes, and sensor quantization tests."""

import dataclasses
import math

import pytest
from pidpendulum.contracts import Action, BridgeMode, Validity
from pidpendulum.simulator.mechanics import PlantState, ReducedFurutaPlant
from pidpendulum.simulator.motor import (
    CharacterizedMotor,
    EffectiveDriveParameters,
    MotorParameters,
    QuasiStaticMotor,
)
from pidpendulum.simulator.sensors import (
    NonlinearModelStateEstimator,
    QuantizedStateEstimator,
    SensorModel,
    SensorParameters,
)


def test_cyclic_adc_front_end_counts_forward_and_reverse_wraps():
    """Confirm hysteretic topology in both directions despite arbitrary gap codes."""
    forward = NonlinearModelStateEstimator()
    forward_positions = [
        forward._decode_cyclic_pendulum(count)
        for count in (
            4000,
            3500,
            2000,
            500,
            200,
            100,
            20,
            0,
            1200,
            2500,
            3800,
            4090,
            4091,
            4092,
            4093,
            4094,
            4095,
        )
    ]
    assert forward.completed_pendulum_adc_wrap_count == 1
    assert forward_positions[-1] - forward_positions[0] == pytest.approx(
        2.0 * math.pi, abs=0.2
    )

    reverse = NonlinearModelStateEstimator()
    reverse_positions = [
        reverse._decode_cyclic_pendulum(count)
        for count in (
            50,
            600,
            2000,
            3500,
            3900,
            4050,
            4095,
            2800,
            1400,
            200,
            5,
            4,
            3,
            2,
            1,
            0,
        )
    ]
    assert reverse.completed_pendulum_adc_wrap_count == 1
    assert reverse_positions[-1] - reverse_positions[0] == pytest.approx(
        -2.0 * math.pi, abs=0.2
    )


def test_cyclic_adc_front_end_recognizes_reverse_wrap_when_started_near_high_rail():
    """Unlock a real startup crossing without treating stationary rail noise as one."""
    estimator = NonlinearModelStateEstimator()
    positions = [
        estimator._decode_cyclic_pendulum(count)
        for count in (
            3938,
            3936,
            3940,
            3970,
            4010,
            4050,
            4094,
            3200,
            1800,
            200,
            2,
            1,
            0,
            2,
            0,
            1,
        )
    ]
    assert estimator.completed_pendulum_adc_wrap_count == 1
    assert estimator._pendulum_adc_turns == -1
    assert positions[-1] < positions[0]


def test_cyclic_adc_front_end_counts_immediate_return_after_completed_crossing():
    """Rearm after a small valid-track excursion and count the return crossing."""
    estimator = NonlinearModelStateEstimator()
    for count in (
        3938,
        3970,
        4010,
        4050,
        4094,
        2500,
        1000,
        2,
        1,
        0,
        2,
        0,
        1,
        80,
        160,
        240,
        160,
        80,
        20,
        1200,
        2800,
        4090,
        4091,
        4092,
        4093,
        4094,
        4095,
    ):
        estimator._decode_cyclic_pendulum(count)
    assert estimator.completed_pendulum_adc_wrap_count == 2
    assert estimator._pendulum_adc_turns == 0


@pytest.mark.parametrize("direction", (-1, 1))
def test_cyclic_adc_front_end_tracks_nominal_high_speed_crossing(direction):
    """Resolve both crossing directions at the simulated 26.5 rad/s peak rate."""
    sensors = SensorModel()
    estimator = NonlinearModelStateEstimator()
    speed_rad_s = 26.5
    dt_s = 0.005
    sample_count = math.ceil((2.0 * math.pi + 0.5) / (speed_rad_s * dt_s))
    for index in range(sample_count):
        angle = direction * speed_rad_s * index * dt_s
        sample = sensors.sample(
            PlantState(
                pendulum_position_rad=angle,
                pendulum_velocity_rad_s=direction * speed_rad_s,
            ),
            index + 1,
            index * 5_000_000,
            7.4,
        )
        estimator._decode_cyclic_pendulum(sample.pendulum_adc_count)
    assert estimator.completed_pendulum_adc_wrap_count == 1
    assert estimator._pendulum_adc_turns == direction


def test_nonlinear_estimator_safely_bridges_or_invalidates_adc_gap():
    """Never expose an inaccurate pendulum state while withholding gap codes."""
    sensors = SensorModel()
    plant = ReducedFurutaPlant(
        initial_state=PlantState(
            pendulum_position_rad=-0.65,
            pendulum_velocity_rad_s=1.2,
        )
    )
    estimator = NonlinearModelStateEstimator(
        sensor_parameters=sensors.parameters,
        plant_parameters=plant.parameters,
    )
    raw_invalid = 0
    predicted_errors = []
    for index in range(160):
        sample = sensors.sample(plant.state, index + 1, index * 5_000_000, 7.4)
        raw_was_valid = bool(sample.validity & Validity.PENDULUM_ADC)
        # Hardware reports electrical read success, not track-gap validity. Feed
        # floating full-range gap counts as apparently valid to exercise the
        # estimator's innovation gate rather than the simulator's truth flag.
        sample = dataclasses.replace(
            sample, validity=sample.validity | Validity.PENDULUM_ADC
        )
        estimate = estimator.update(sample, 0.005)
        if not raw_was_valid:
            raw_invalid += 1
            if estimate.validity & Validity.PENDULUM_POSITION:
                predicted_errors.append(
                    math.atan2(
                        math.sin(
                            estimate.pendulum_position_rad
                            - plant.state.pendulum_position_rad
                        ),
                        math.cos(
                            estimate.pendulum_position_rad
                            - plant.state.pendulum_position_rad
                        ),
                    )
                )
        plant.step_rk4(0.005, lambda _arm_rate: 0.0)
    assert raw_invalid > 10
    assert predicted_errors
    assert max(abs(error) for error in predicted_errors) < 0.05
    assert estimator.rejected_pendulum_measurement_count > 0


def test_nonlinear_estimator_invalidates_and_reacquires_after_rejection_burst():
    """Bound stale prediction and require a consistent non-rail recovery sequence."""
    sensors = SensorModel()
    estimator = NonlinearModelStateEstimator()
    timestamp_ns = 0
    initial = sensors.sample(PlantState(), 1, timestamp_ns, 7.4)
    estimate = estimator.update(initial, 0.005)
    assert estimate.validity & Validity.PENDULUM_POSITION

    for sequence in range(2, 22):
        timestamp_ns += 5_000_000
        corrupted = dataclasses.replace(
            sensors.sample(PlantState(), sequence, timestamp_ns, 7.4),
            pendulum_adc_count=2000,
            validity=Validity.ARM_ENCODER | Validity.PENDULUM_ADC,
        )
        estimate = estimator.update(corrupted, 0.005)
    assert not estimator.pendulum_prediction_valid
    assert not estimate.validity & Validity.PENDULUM_POSITION

    for offset in range(22, 28):
        timestamp_ns += 5_000_000
        recovery = dataclasses.replace(
            sensors.sample(PlantState(), offset, timestamp_ns, 7.4),
            pendulum_adc_count=initial.pendulum_adc_count,
            validity=Validity.ARM_ENCODER | Validity.PENDULUM_ADC,
        )
        estimate = estimator.update(recovery, 0.005)
    assert estimator.pendulum_prediction_valid
    assert estimator.last_pendulum_measurement_accepted
    assert estimator.consecutive_pendulum_rejection_count == 0
    assert estimate.validity & Validity.PENDULUM_POSITION


def test_nonlinear_estimator_tracks_model_driven_reversal_inside_adc_gap():
    """Predict a passive turnaround and reacquire the same edge without a turn error."""
    sensors = SensorModel()
    plant = ReducedFurutaPlant(
        initial_state=PlantState(
            pendulum_position_rad=-0.15,
            pendulum_velocity_rad_s=-3.0,
        )
    )
    estimator = NonlinearModelStateEstimator(
        sensor_parameters=sensors.parameters,
        plant_parameters=plant.parameters,
    )
    gap_samples = 0
    reversed_in_gap = False
    previous_true_rate = plant.state.pendulum_velocity_rad_s
    errors = []
    unwrapped_errors = []
    estimates = []
    for index in range(160):
        sample = sensors.sample(plant.state, index + 1, index * 5_000_000, 7.4)
        raw_was_valid = bool(sample.validity & Validity.PENDULUM_ADC)
        sample = dataclasses.replace(
            sample, validity=sample.validity | Validity.PENDULUM_ADC
        )
        estimate = estimator.update(sample, 0.005)
        if not raw_was_valid:
            gap_samples += 1
            reversed_in_gap |= (
                previous_true_rate < 0.0 and plant.state.pendulum_velocity_rad_s >= 0.0
            )
        previous_true_rate = plant.state.pendulum_velocity_rad_s
        errors.append(
            math.atan2(
                math.sin(
                    estimate.pendulum_position_rad - plant.state.pendulum_position_rad
                ),
                math.cos(
                    estimate.pendulum_position_rad - plant.state.pendulum_position_rad
                ),
            )
        )
        unwrapped_errors.append(
            estimate.pendulum_position_rad - plant.state.pendulum_position_rad
        )
        estimates.append((plant.state, estimate, raw_was_valid))
        plant.step_rk4(0.005, lambda _arm_rate: 0.0)
    assert gap_samples > 10
    assert reversed_in_gap
    assert max(abs(error) for error in errors) < 0.05
    initial_turn_offset = round(unwrapped_errors[0] / (2.0 * math.pi))
    assert (
        max(
            abs(error - initial_turn_offset * 2.0 * math.pi)
            for error in unwrapped_errors
        )
        < 0.05
    )
    recovered = [item for item in estimates if item[2]][-20:]
    assert recovered[-1][1].pendulum_velocity_rad_s > 0.0


@pytest.mark.parametrize(
    "initial_angle,initial_rate,reversal_depth_samples",
    (
        *((-0.15, -speed, depth) for speed in (3.0, 3.5) for depth in (2, 5, 10)),
        *((-0.57, speed, depth) for speed in (3.0, 3.5) for depth in (2, 5, 10)),
    ),
)
def test_nonlinear_estimator_recovers_or_invalidates_unmodeled_gap_reversal(
    initial_angle, initial_rate, reversal_depth_samples
):
    """Never retain a valid wrong-revolution estimate after an external reversal."""
    sensors = SensorModel()
    plant = ReducedFurutaPlant(
        initial_state=PlantState(
            pendulum_position_rad=initial_angle,
            pendulum_velocity_rad_s=initial_rate,
        )
    )
    estimator = NonlinearModelStateEstimator(
        sensor_parameters=sensors.parameters,
        plant_parameters=plant.parameters,
    )
    gap_samples = 0
    impulse_applied = False
    reentry_index = None
    outcomes = []
    for index in range(160):
        sample = sensors.sample(plant.state, index + 1, index * 5_000_000, 7.4)
        raw_was_valid = bool(sample.validity & Validity.PENDULUM_ADC)
        sample = dataclasses.replace(
            sample, validity=sample.validity | Validity.PENDULUM_ADC
        )
        estimate = estimator.update(sample, 0.005)
        if not raw_was_valid:
            gap_samples += 1
            if gap_samples == reversal_depth_samples:
                # Represent an unmeasured external impulse after estimator update;
                # neither applied motor action nor the process model sees it.
                plant.state = dataclasses.replace(
                    plant.state,
                    pendulum_velocity_rad_s=-plant.state.pendulum_velocity_rad_s,
                )
                impulse_applied = True
        elif impulse_applied and reentry_index is None:
            reentry_index = index
        error = math.atan2(
            math.sin(
                estimate.pendulum_position_rad - plant.state.pendulum_position_rad
            ),
            math.cos(
                estimate.pendulum_position_rad - plant.state.pendulum_position_rad
            ),
        )
        raw_error = estimate.pendulum_position_rad - plant.state.pendulum_position_rad
        outcomes.append((index, error, raw_error, estimate.validity))
        plant.step_rk4(0.005, lambda _arm_rate: 0.0)
    assert impulse_applied and reentry_index is not None
    after_reentry = [item for item in outcomes if item[0] >= reentry_index]
    initial_turn_offset = round(outcomes[0][2] / (2.0 * math.pi))
    safely_resolved = [
        item
        for item in after_reentry[:40]
        if abs(item[1]) < 0.1 or not item[3] & Validity.PENDULUM_POSITION
    ]
    assert safely_resolved
    if estimator.last_pendulum_adc_position_rad is not None:
        # Absolute branch equality is observable only on the resistive track;
        # a trace ending inside the gap can qualify prediction modulo 2*pi but
        # cannot independently prove its final revolution offset.
        assert abs(after_reentry[-1][2] - initial_turn_offset * 2.0 * math.pi) < 0.05
        assert abs(after_reentry[-1][1]) < 0.05
    else:
        assert abs(after_reentry[-1][1]) < 0.11


def test_bridge_modes_are_behaviorally_distinct():
    """Protect braking back-EMF and explicit COAST/STANDBY mode identity."""
    motor = QuasiStaticMotor()
    drive = motor.evaluate(Action(bridge_mode=BridgeMode.DRIVE, duty=0.2), 1.0)
    brake = motor.evaluate(Action(bridge_mode=BridgeMode.BRAKE), 1.0)
    coast = motor.evaluate(Action(bridge_mode=BridgeMode.COAST), 1.0)
    standby = motor.evaluate(Action(), 1.0)
    assert drive.armature_voltage_v > 0.0
    assert brake.arm_torque_n_m < 0.0
    assert coast.current_a == coast.arm_torque_n_m == 0.0
    assert standby.current_a == standby.arm_torque_n_m == 0.0
    assert brake != coast
    assert coast.bridge_mode != standby.bridge_mode


def test_motor_current_is_not_artificially_saturated():
    """A voltage-driven TB6612 model must expose, not conceal, excess current."""
    motor = QuasiStaticMotor()
    result = motor.evaluate(Action(bridge_mode=BridgeMode.DRIVE, duty=1.0), -100.0)
    assert result.current_a > 2.0


def test_installed_motor_parameters_reproduce_measured_high_speed_point():
    """Lock empirical resistance/Ke against the 3 V arm-speed observation."""
    parameters = MotorParameters(bus_voltage_v=3.0, driver_resistance_ohm=1e-12)
    motor = QuasiStaticMotor(parameters)
    measured = motor.evaluate(Action(bridge_mode=BridgeMode.DRIVE, duty=1.0), 11.08)
    assert parameters.resistance_ohm == 3.95
    assert parameters.back_emf_v_s_rad == 0.0107
    assert parameters.torque_constant_n_m_a == 0.0107
    assert measured.current_a == pytest.approx(0.16, abs=0.002)


def test_encoder_and_adc_quantize_then_estimate_in_si_units():
    """Verify one measured-resolution encoder count and upright ADC conversion."""
    sensors = SensorModel()
    state = PlantState(2.0 * math.pi / 1080.0, math.pi, 0.0, 0.0)
    raw = sensors.sample(state, 1, 0, 7.4)
    assert raw.arm_encoder_count == 1
    assert raw.validity & Validity.PENDULUM_ADC
    estimator = QuantizedStateEstimator(sensors.parameters)
    estimated = estimator.update(raw, 0.005)
    assert math.isclose(estimated.arm_position_rad, state.arm_position_rad)
    adc_resolution = (
        sensors.parameters.pendulum_electrical_span_rad / sensors.adc_max_count
    )
    # A cyclic absolute sensor cannot distinguish +pi from -pi at startup, so
    # compare the shortest angular distance rather than an arbitrary turn index.
    pendulum_error = math.atan2(
        math.sin(estimated.pendulum_position_rad - math.pi),
        math.cos(estimated.pendulum_position_rad - math.pi),
    )
    assert abs(pendulum_error) <= adc_resolution / 2.0 + 1e-15


def test_adc_electrical_gap_is_invalid_despite_continuous_mechanical_rotation():
    """Model the measured floating WDD35D4 gap as arbitrary invalid counts."""
    sensors = SensorModel()
    gap_center = math.radians(-20.612629594722)
    first = sensors.sample(PlantState(0.0, gap_center, 0.0, 0.0), 1, 0, 7.4)
    second = sensors.sample(PlantState(0.0, gap_center, 0.0, 0.0), 2, 0, 7.4)
    assert not first.validity & Validity.PENDULUM_ADC
    assert not second.validity & Validity.PENDULUM_ADC
    assert first.pendulum_adc_count != second.pendulum_adc_count


def test_default_pendulum_calibration_reproduces_cardinal_measurements():
    """Lock the measured down, horizontal, upright, and horizontal ADC fit."""
    sensors = SensorModel()
    expected_counts = (3927, 2866, 1805, 744)
    for index, (angle, expected) in enumerate(
        zip(
            (0.0, 0.5 * math.pi, math.pi, 1.5 * math.pi),
            expected_counts,
            strict=True,
        ),
        start=1,
    ):
        raw = sensors.sample(PlantState(0.0, angle, 0.0, 0.0), index, 0, 7.4)
        assert raw.validity & Validity.PENDULUM_ADC
        assert raw.pendulum_adc_count == pytest.approx(expected, abs=1)


def test_estimator_unwraps_forward_and_reverse_across_invalid_track_gap():
    """Protect continuous multi-turn angle recovery on both gap-crossing directions."""
    # Use positive polarity here so the test angles read directly in electrical
    # order; the default negative-polarity empirical mapping is protected by
    # the separate cardinal-point calibration test above.
    sensors = SensorModel(
        SensorParameters(
            pendulum_track_start_rad=-0.5 * math.pi + 0.05,
            pendulum_electrical_span_rad=2.0 * math.pi - 0.1,
            pendulum_sign=1,
        )
    )
    estimator = QuantizedStateEstimator(sensors.parameters)
    start = sensors.parameters.pendulum_track_start_rad
    span = sensors.parameters.pendulum_electrical_span_rad
    before_gap = start + span - 0.01
    gap = start + span + 0.05
    after_gap = start + 2.0 * math.pi + 0.01

    forward = []
    forward_raw = []
    for sequence, angle in enumerate((before_gap, gap, after_gap), start=1):
        sample = sensors.sample(
            PlantState(0.0, angle, 0.0, 0.0), sequence, sequence * 5_000_000, 7.4
        )
        forward_raw.append(sample)
        forward.append(estimator.update(sample, 0.005))
    assert forward[0].validity & Validity.PENDULUM_POSITION
    assert not forward_raw[1].validity & Validity.PENDULUM_ADC
    assert forward[1].validity & Validity.PENDULUM_POSITION
    assert forward[2].pendulum_position_rad > forward[0].pendulum_position_rad
    assert forward[2].pendulum_position_rad == pytest.approx(after_gap, abs=0.002)

    estimator.reset()
    reverse = []
    for sequence, angle in enumerate((after_gap, gap, before_gap), start=1):
        sample = sensors.sample(
            PlantState(0.0, angle, 0.0, 0.0), sequence, sequence * 5_000_000, 7.4
        )
        reverse.append(estimator.update(sample, 0.005))
    assert reverse[2].pendulum_position_rad < reverse[0].pendulum_position_rad
    # A cyclic sensor cannot know the historical turn count at startup. The
    # first valid branch anchors this run one revolution below the truth input,
    # after which reverse continuity must still be correct.
    assert reverse[2].pendulum_position_rad == pytest.approx(
        before_gap - 2.0 * math.pi, abs=0.002
    )


def test_slip_ring_noise_and_dropout_are_configurable_and_deterministic():
    """Make repeatable fault studies possible without claiming measured noise."""
    parameters = SensorParameters(
        slip_ring_noise_peak_counts=3,
        slip_ring_dropout_period_samples=4,
        slip_ring_dropout_duration_samples=1,
    )
    sensors = SensorModel(parameters)
    state = PlantState(pendulum_position_rad=0.0)
    first = sensors.sample(state, 1, 0, 7.4)
    repeated = sensors.sample(state, 1, 0, 7.4)
    second = sensors.sample(state, 2, 0, 7.4)
    assert first == repeated
    assert not first.validity & Validity.PENDULUM_ADC
    assert second.validity & Validity.PENDULUM_ADC


def test_estimator_propagates_short_dropout_then_invalidates_long_outage():
    """Bound dead-zone bridging so a stale estimate cannot remain valid forever."""
    parameters = SensorParameters(
        slip_ring_dropout_period_samples=20,
        slip_ring_dropout_duration_samples=12,
        pendulum_max_propagation_s=0.01,
    )
    sensors = SensorModel(parameters)
    estimator = QuantizedStateEstimator(parameters)
    valid_angle = 0.0
    # Begin after the scheduled dropout to establish a measured state and rate.
    for sequence in (13, 14):
        sample = sensors.sample(
            PlantState(pendulum_position_rad=valid_angle),
            sequence,
            sequence * 5_000_000,
            7.4,
        )
        estimate = estimator.update(sample, 0.005)
        assert estimate.validity & Validity.PENDULUM_POSITION
    short_dropout = sensors.sample(
        PlantState(pendulum_position_rad=valid_angle), 21, 75_000_000, 7.4
    )
    short_estimate = estimator.update(short_dropout, 0.005)
    assert short_estimate.validity & Validity.PENDULUM_POSITION
    assert short_estimate.pendulum_velocity_rad_s == estimate.pendulum_velocity_rad_s
    long_dropout = sensors.sample(
        PlantState(pendulum_position_rad=valid_angle), 22, 80_000_000, 7.4
    )
    # Floating representation can place exactly 10 ms infinitesimally above
    # the bound, so use one additional invalid sample to test definite expiry.
    estimator.update(long_dropout, 0.005)
    expired_dropout = sensors.sample(
        PlantState(pendulum_position_rad=valid_angle), 23, 85_000_000, 7.4
    )
    expired_estimate = estimator.update(expired_dropout, 0.005)
    assert not expired_estimate.validity & Validity.PENDULUM_POSITION


def test_filtered_velocity_tracks_constant_rate_without_count_impulses():
    """Require useful rate convergence while suppressing encoder quantization spikes."""
    parameters = SensorParameters(velocity_filter_cutoff_hz=8.0)
    sensors = SensorModel(parameters)
    estimator = QuantizedStateEstimator(parameters)
    estimates = []
    for tick in range(201):
        time_s = tick * 0.005
        sample = sensors.sample(
            PlantState(
                arm_position_rad=0.5 * time_s,
                pendulum_position_rad=math.pi + 0.25 * time_s,
            ),
            tick,
            round(time_s * 1e9),
            7.4,
        )
        estimates.append(estimator.update(sample, 0.005))
    settled = estimates[-40:]
    assert max(abs(item.arm_velocity_rad_s) for item in settled) < 0.8
    assert sum(item.arm_velocity_rad_s for item in settled) / len(
        settled
    ) == pytest.approx(0.5, abs=0.03)
    assert sum(item.pendulum_velocity_rad_s for item in settled) / len(
        settled
    ) == pytest.approx(0.25, abs=0.02)


def test_estimator_uses_sample_timestamp_and_reset_restores_warmup():
    """Protect irregular timing semantics and prevent stale rates after reset."""
    sensors = SensorModel(SensorParameters(velocity_filter_cutoff_hz=8.0))
    estimator = QuantizedStateEstimator(sensors.parameters)
    first = sensors.sample(PlantState(), 1, 1_000_000, 7.4)
    second = sensors.sample(
        PlantState(arm_position_rad=2.0 * math.pi / 1080.0),
        2,
        11_000_000,
        7.4,
    )
    assert not estimator.update(first, 0.005).validity & Validity.ARM_VELOCITY
    rate = estimator.update(second, 0.005).arm_velocity_rad_s
    expected_raw_rate = (2.0 * math.pi / 1080.0) / 0.010
    expected_alpha = 1.0 - math.exp(-2.0 * math.pi * 8.0 * 0.010)
    assert rate == pytest.approx(expected_alpha * expected_raw_rate)
    estimator.reset()
    restarted = estimator.update(second, 0.005)
    assert not restarted.validity & Validity.ARM_VELOCITY


def test_estimator_rejects_duplicate_or_reversed_timestamps():
    """Fail explicitly when elapsed time cannot define a physical derivative."""
    sensors = SensorModel()
    estimator = QuantizedStateEstimator(sensors.parameters)
    estimator.update(sensors.sample(PlantState(), 1, 10, 7.4), 0.005)
    with pytest.raises(ValueError, match="timestamps"):
        estimator.update(sensors.sample(PlantState(), 2, 10, 7.4), 0.005)


def test_characterized_motor_distinguishes_coast_and_brake_losses():
    """Measured BRAKE damping must stop either rotation faster than COAST."""
    motor = CharacterizedMotor()
    for speed in (-10.0, 10.0):
        coast = motor.evaluate(Action(bridge_mode=BridgeMode.COAST), speed)
        brake = motor.evaluate(Action(bridge_mode=BridgeMode.BRAKE), speed)
        assert coast.arm_torque_n_m * speed < 0.0
        assert brake.arm_torque_n_m * speed < 0.0
        assert abs(brake.arm_torque_n_m) > abs(coast.arm_torque_n_m)


def test_characterized_motor_clamps_sub_breakaway_drive_at_rest():
    """Sliding Coulomb loss must not make a weak command accelerate backward."""
    electrical = MotorParameters(bus_voltage_v=1.0)
    motor = CharacterizedMotor(electrical_parameters=electrical)
    weak = motor.evaluate(Action(bridge_mode=BridgeMode.DRIVE, duty=0.1), 0.0)
    strong = motor.evaluate(Action(bridge_mode=BridgeMode.DRIVE, duty=0.5), 0.0)
    assert weak.arm_torque_n_m == 0.0
    assert strong.arm_torque_n_m > 0.0


def test_characterized_motor_maps_acceleration_through_reference_inertia():
    """The empirical gain must enter coupled mechanics as generalized torque."""
    effective = EffectiveDriveParameters()
    electrical = MotorParameters(bus_voltage_v=8.0)
    motor = CharacterizedMotor(effective, electrical)
    result = motor.evaluate(Action(bridge_mode=BridgeMode.DRIVE, duty=-0.5), -2.0)
    expected_acceleration = (
        effective.negative_gain_rad_s2_per_v_duty * -4.0
        - effective.drive_decay_per_s * -2.0
        + effective.negative_drive_coulomb_rad_s2
    )
    assert result.arm_torque_n_m == pytest.approx(
        effective.reference_inertia_kg_m2 * expected_acceleration
    )


def test_nonlinear_estimator_can_select_characterized_drive_prediction():
    """Python estimator selection must mirror the optional native predictor."""
    ideal = NonlinearModelStateEstimator()
    characterized = NonlinearModelStateEstimator(
        effective_drive_parameters=EffectiveDriveParameters()
    )
    drive = Action(bridge_mode=BridgeMode.DRIVE, duty=0.2)
    ideal.observe_applied_action(drive)
    characterized.observe_applied_action(drive)
    state = (0.0, 0.0, 0.0, 0.0)
    ideal_acceleration = ideal._derivative(state)[2]
    characterized_acceleration = characterized._derivative(state)[2]
    assert 0.0 < characterized_acceleration < ideal_acceleration


def test_cyclic_front_end_cancels_false_crossing_after_central_departure():
    """Do not withhold a whole swing after a rail artifact mimics a crossing."""
    estimator = NonlinearModelStateEstimator()
    # Complete one real high-to-low crossing. Four arbitrary central codes are
    # shorter than the six-sample false-candidate cancellation dwell.
    first_crossing = [3934, 4005, 4071, 4094, 3449, 3530, 3527, 3398, 0, 0, 0]
    for adc_count in first_crossing:
        estimator._decode_cyclic_pendulum(adc_count)
    assert estimator.completed_pendulum_adc_wrap_count == 1

    # A low-to-high artifact starts another candidate, but coherent motion back
    # through the central track proves no second electrical crossing occurred.
    false_crossing = [
        10,
        4094,
        4077,
        4059,
        4027,
        3999,
        3964,
        3937,
        3885,
        3820,
        3790,
        3750,
        3700,
        3650,
        3600,
    ]
    decoded = [
        estimator._decode_cyclic_pendulum(adc_count) for adc_count in false_crossing
    ]
    assert estimator.completed_pendulum_adc_wrap_count == 1
    assert estimator._pendulum_adc_gap_direction == 0
    assert decoded[-1] is not None
