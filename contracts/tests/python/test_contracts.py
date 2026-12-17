"""Golden tests preventing Python/native contract semantics from drifting."""

import dataclasses

import pytest
from pidpendulum.contracts import (
    CONTRACT_SCHEMA_VERSION,
    Action,
    BridgeMode,
    EstimatedState,
    Fault,
    RawSample,
    Validity,
)


@pytest.mark.parametrize(
    "value",
    [
        RawSample(
            validity=Validity.ARM_ENCODER | Validity.BATTERY_VOLTAGE,
            faults=Fault.NONE,
            sequence=7,
            timestamp_ns=5_000_000,
            arm_encoder_count=-12,
            pendulum_adc_count=2048,
            battery_voltage_v=7.4,
        ),
        EstimatedState(
            validity=Validity.ARM_POSITION | Validity.PENDULUM_POSITION,
            faults=Fault.NONE,
            sequence=8,
            timestamp_ns=10_000_000,
            arm_position_rad=0.25,
            pendulum_position_rad=-0.5,
        ),
        Action(bridge_mode=BridgeMode.DRIVE, duty=-0.25, diagnostic_led_on=True),
    ],
)
def test_wire_round_trip(value):
    """Protect lossless decoding for every shared Python contract type."""
    assert type(value).from_wire(value.to_wire()) == value


def test_raw_sample_golden_encoding():
    """Lock raw-sample byte order and widths against native fixture drift."""
    sample = RawSample(
        validity=Validity.ARM_ENCODER,
        sequence=1,
        timestamp_ns=2,
        arm_encoder_count=-3,
        pendulum_adc_count=4,
        battery_voltage_v=0.0,
    )
    assert sample.to_wire().hex() == (
        "0200010000000000000001000000000000000200000000000000"
        "fdffffffffffffff04000000000000000000"
    )


def test_estimated_state_golden_encoding():
    """Lock estimated-state byte order and SI binary64 field representation."""
    state = EstimatedState(
        validity=Validity.ARM_POSITION,
        sequence=1,
        timestamp_ns=2,
        arm_position_rad=1.0,
        pendulum_position_rad=-2.0,
        arm_velocity_rad_s=0.5,
        pendulum_velocity_rad_s=-0.5,
    )
    assert state.to_wire().hex() == (
        "0200080000000000000001000000000000000200000000000000"
        "000000000000f03f00000000000000c0000000000000e03f"
        "000000000000e0bf"
    )


def test_action_golden_encoding():
    """Lock bridge enum, signed duty, and diagnostic flag wire positions."""
    action = Action(bridge_mode=BridgeMode.DRIVE, duty=-0.25, diagnostic_led_on=True)
    assert action.to_wire().hex() == "020003000000000000d0bf01"


def test_zero_requires_explicit_validity():
    """Prove unavailable sensor data cannot masquerade as a measured zero."""
    unavailable = RawSample(arm_encoder_count=0)
    measured_zero = dataclasses.replace(unavailable, validity=Validity.ARM_ENCODER)
    assert not (unavailable.validity & Validity.ARM_ENCODER)
    assert measured_zero.validity & Validity.ARM_ENCODER


def test_unknown_schema_is_rejected():
    """Fail closed when a writer requests unsupported contract semantics."""
    value = RawSample(schema_version=CONTRACT_SCHEMA_VERSION + 1)
    with pytest.raises(ValueError, match="schema version"):
        value.to_wire()


def test_action_rejects_out_of_range_duty():
    """Keep malformed normalized duty outside the native/Python boundary."""
    with pytest.raises(ValueError, match="duty"):
        Action(bridge_mode=BridgeMode.DRIVE, duty=1.01).to_wire()
