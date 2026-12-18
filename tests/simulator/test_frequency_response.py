"""Deterministic regression tests for sinusoidal PWM response analysis."""

import math

import numpy as np
import pytest
from pidpendulum.simulator.frequency_response import (
    FrequencySweepConfig,
    _fit_fundamental,
    _harmonic_distortion,
    run_frequency_sweep,
)


def test_lock_in_fit_recovers_gain_phase_and_rejects_drift():
    """Protect gain/phase semantics from offset or free-arm linear drift."""
    time_s = np.arange(0.0, 8.0, 0.005)
    frequency_hz = 1.25
    amplitude = 0.4
    phase_rad = math.radians(-35.0)
    values = (
        1.2
        + 0.03 * time_s
        + amplitude * np.sin(2.0 * math.pi * frequency_hz * time_s + phase_rad)
    )
    fitted_amplitude, fitted_phase, residual = _fit_fundamental(
        time_s, values, frequency_hz
    )
    assert fitted_amplitude == pytest.approx(amplitude, abs=1e-12)
    assert fitted_phase == pytest.approx(phase_rad, abs=1e-12)
    assert residual < 1e-12

    # Starting the observation halfway through a non-integer number of cycles
    # must not redefine phase zero to mean the measurement-window boundary.
    shifted_time_s = time_s + 0.37
    shifted_values = (
        1.2
        + 0.03 * shifted_time_s
        + amplitude * np.sin(2.0 * math.pi * frequency_hz * shifted_time_s + phase_rad)
    )
    shifted_amplitude, shifted_phase, shifted_residual = _fit_fundamental(
        shifted_time_s, shifted_values, frequency_hz
    )
    assert shifted_amplitude == pytest.approx(amplitude, abs=1e-12)
    assert shifted_phase == pytest.approx(phase_rad, abs=1e-12)
    assert shifted_residual < 1e-12


def test_harmonic_distortion_reports_known_second_harmonic():
    """Verify the nonlinearity metric excludes the fitted fundamental itself."""
    time_s = np.arange(0.0, 8.0, 0.005)
    fundamental = np.sin(2.0 * math.pi * time_s)
    values = fundamental + 0.1 * np.sin(4.0 * math.pi * time_s)
    assert _harmonic_distortion(time_s, values, 1.0, 1.0) == pytest.approx(
        0.1, abs=1e-12
    )


def test_short_sweep_is_finite_deterministic_and_uses_signed_pwm():
    """Exercise plant integration and both angle-response outputs end to end."""
    config = FrequencySweepConfig(
        analysis_id="test-sweep",
        frequencies_hz=(1.0,),
        duty_amplitudes=(0.001, 0.002),
        control_period_s=0.005,
        integration_step_s=0.00025,
        settling_duration_s=0.1,
        measurement_cycles=2,
        minimum_measurement_duration_s=2.0,
        parallel_jobs=1,
    )
    first, _motor = run_frequency_sweep(config)
    second, _motor = run_frequency_sweep(config)
    assert first == second
    assert len(first) == 2
    point = first[0]
    assert point.arm_gain_rad_per_duty > 0.0
    assert point.pendulum_gain_rad_per_duty > 0.0
    assert all(
        math.isfinite(value)
        for value in (
            point.arm_gain_db,
            point.arm_phase_deg,
            point.pendulum_gain_db,
            point.pendulum_phase_deg,
            point.peak_abs_motor_current_a,
            point.arm_encoder_amplitude_counts,
            point.pendulum_adc_amplitude_counts,
            point.arm_harmonic_distortion_ratio,
            point.pendulum_harmonic_distortion_ratio,
        )
    )
