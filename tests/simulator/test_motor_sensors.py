"""Motor electrical relationships, bridge modes, and sensor quantization tests."""

import math

from pidpendulum.contracts import Action, BridgeMode, Validity
from pidpendulum.simulator.mechanics import PlantState
from pidpendulum.simulator.motor import MotorParameters, QuasiStaticMotor
from pidpendulum.simulator.sensors import QuantizedStateEstimator, SensorModel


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


def test_family_priors_reproduce_stall_current_and_no_load_speed():
    """Lock the documented 12 V/3.2 A/549 RPM family-data derivation."""
    parameters = MotorParameters(bus_voltage_v=12.0, driver_resistance_ohm=1e-12)
    motor = QuasiStaticMotor(parameters)
    stall = motor.evaluate(Action(bridge_mode=BridgeMode.DRIVE, duty=1.0), 0.0)
    assert math.isclose(stall.current_a, 3.2, rel_tol=1e-9)
    no_load_arm_speed = 549.0 * 2.0 * math.pi / 60.0
    no_load = motor.evaluate(
        Action(bridge_mode=BridgeMode.DRIVE, duty=1.0), no_load_arm_speed
    )
    assert abs(no_load.current_a) < 0.02


def test_encoder_and_adc_quantize_then_estimate_in_si_units():
    """Verify one encoder count and upright ADC conversion within half an LSB."""
    sensors = SensorModel()
    state = PlantState(2.0 * math.pi / 1040.0, math.pi, 0.0, 0.0)
    raw = sensors.sample(state, 1, 0, 7.4)
    assert raw.arm_encoder_count == 1
    assert raw.validity & Validity.PENDULUM_ADC
    estimator = QuantizedStateEstimator(sensors.parameters)
    estimated = estimator.update(raw, 0.005)
    assert math.isclose(estimated.arm_position_rad, state.arm_position_rad)
    adc_resolution = (
        sensors.parameters.pendulum_max_rad - sensors.parameters.pendulum_min_rad
    ) / sensors.adc_max_count
    assert abs(estimated.pendulum_position_rad - math.pi) <= (
        adc_resolution / 2.0 + 1e-15
    )


def test_adc_outside_calibrated_branch_is_explicitly_invalid():
    """A clamped rail value must not masquerade as a valid endpoint sample."""
    sensors = SensorModel()
    raw = sensors.sample(PlantState(0.0, 10.0, 0.0, 0.0), 1, 0, 7.4)
    assert not raw.validity & Validity.PENDULUM_ADC
    assert raw.pendulum_adc_count == sensors.adc_max_count
