"""Unit tests for the lumped detached-arm trajectory model."""

import numpy as np
from pidpendulum.detached_arm_fit import (
    LumpedParameters,
    Trace,
    current_model_parameters,
    simulate_trace,
)


def _trace(sign):
    """Create a short exact-timestamp pulse followed by coast-down."""
    time_s = np.arange(0.0, 0.105, 0.005)
    duty = np.zeros_like(time_s)
    duty[:10] = sign * 0.25
    return Trace(
        index=1,
        block=1,
        drive_duty=sign * 0.25,
        duration_ms=50,
        time_s=time_s,
        position_rad=np.zeros_like(time_s),
        duty=duty,
        battery_v=np.full_like(time_s, 8.0),
    )


def test_symmetric_parameters_produce_mirrored_trajectories():
    """Sign handling must not invent asymmetry when parameters are symmetric."""
    parameters = LumpedParameters(14.0, 14.0, 3.0, 5.0, 5.0, 0.2, 7.0, 7.0)
    positive = simulate_trace(_trace(1), parameters)
    negative = simulate_trace(_trace(-1), parameters)
    np.testing.assert_allclose(positive, -negative, atol=1.0e-12)


def test_current_model_reduction_matches_documented_baseline():
    """Guard the comparison against silent changes to maintained constants."""
    baseline = current_model_parameters()
    assert np.isclose(baseline.positive_gain_rad_s2_per_v_duty, 46.9330692)
    assert np.isclose(baseline.drive_decay_per_s, 11.9078408)
    assert baseline.positive_drive_coulomb_rad_s2 == 0.0
