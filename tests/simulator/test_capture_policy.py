"""Tests for the simulation-only trajectory-library capture policy."""

import numpy as np
from pidpendulum.capture_policy import (
    CapturePolicyConfig,
    TrajectoryLibraryCapturePolicy,
)
from pidpendulum.simulator.mechanics import PlantState


def test_capture_policy_returns_exact_nearby_expert_duty():
    """An exact library state must dominate inverse-distance interpolation."""
    config = CapturePolicyConfig(neighbor_count=1)
    policy = TrajectoryLibraryCapturePolicy(
        np.array([[0.0, 1.0, 0.0, 0.0, 0.0]]), np.array([0.125]), config
    )
    duty = policy.requested_duty(
        PlantState(pendulum_position_rad=np.pi), arm_origin_rad=0.0
    )
    assert abs(duty - 0.125) < 1e-12


def test_capture_policy_rejects_library_duty_above_authority():
    """Do not silently clip malformed expert data during policy construction."""
    try:
        TrajectoryLibraryCapturePolicy(
            np.zeros((5, 5)), np.full(5, 0.21), CapturePolicyConfig()
        )
    except ValueError as error:
        assert "exceeds configured duty" in str(error)
    else:
        raise AssertionError("over-authority capture library was accepted")


def test_capture_policy_history_embeds_delayed_state_and_action():
    """Make response history observable without changing the current state."""
    config = CapturePolicyConfig(neighbor_count=1, history_ticks=10)
    policy = TrajectoryLibraryCapturePolicy(
        np.zeros((1, config.feature_count)), np.zeros(1), config
    )
    current = PlantState(pendulum_position_rad=np.pi)
    first = policy.feature(current, 0.0, current, 0.0)
    delayed = PlantState(
        arm_position_rad=0.1,
        pendulum_position_rad=np.pi + 0.2,
        arm_velocity_rad_s=1.0,
        pendulum_velocity_rad_s=-2.0,
    )
    second = policy.feature(current, 0.0, delayed, 0.1)
    assert first.shape == (8,)
    assert np.array_equal(first[:5], second[:5])
    assert not np.array_equal(first[5:], second[5:])
