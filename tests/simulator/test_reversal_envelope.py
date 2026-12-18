"""Regression tests for inductive acceleration and reversal analysis."""

import pytest
from pidpendulum.contracts import Action, BridgeMode
from pidpendulum.simulator.motor import InductiveDriveMotor
from pidpendulum.simulator.reversal_envelope import (
    ReversalEnvelopeConfig,
    run_reversal_envelope,
)


def test_inductive_motor_current_is_continuous_state_not_algebraic_jump():
    """Protect the key distinction from the quasi-static motor at a reversal."""
    motor = InductiveDriveMotor(inductance_h=0.001)
    positive = Action(bridge_mode=BridgeMode.DRIVE, duty=0.5)
    negative = Action(bridge_mode=BridgeMode.DRIVE, duty=-0.5)
    current_a = 0.4
    assert motor.evaluate(positive, current_a).current_a == current_a
    assert motor.evaluate(negative, current_a).current_a == current_a
    assert motor.current_derivative(negative, 0.0, current_a) < 0.0


def test_reversal_envelope_is_deterministic_and_reversal_exceeds_start_peak():
    """Verify coupled integration and the back-EMF-assisted reversal scenario."""
    config = ReversalEnvelopeConfig(
        analysis_id="test-reversal",
        duty_fractions=(0.25,),
        acceleration_duration_s=0.05,
        reversal_duration_s=0.05,
        motor_inductances_h=(0.001,),
        integration_step_s=0.000025,
        sample_period_s=0.001,
    )
    first, _motor = run_reversal_envelope(config)
    second, _motor = run_reversal_envelope(config)
    assert first == second
    summary, trace = first[0]
    assert summary.peak_reversal_current_a > summary.peak_start_current_a
    assert summary.current_zero_crossing_after_reversal_s is not None
    assert summary.rms_current_a > 0.0
    assert trace[0]["time_s"] == 0.0
    assert trace[-1]["time_s"] == pytest.approx(0.1)
