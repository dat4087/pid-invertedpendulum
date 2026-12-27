"""Tests for bounded simulation-only predictive capture command search."""

import math

from pidpendulum.contracts import BridgeMode
from pidpendulum.predictive_capture import (
    PredictiveCaptureConfig,
    PredictiveCaptureEnsembleOptimizer,
    PredictiveCaptureOptimizer,
)
from pidpendulum.simulator.mechanics import PlantState


def test_predictive_capture_rejects_nonintegral_horizon():
    """Require both command stages to have deterministic integration counts."""
    config = PredictiveCaptureConfig(horizon_s=0.20025)
    try:
        config.validate()
    except ValueError as error:
        assert "horizon must" in str(error)
    else:
        raise AssertionError("nonintegral predictive horizon was accepted")


def test_predictive_capture_returns_grid_action_and_finite_prediction():
    """Return one bounded first move and a reviewable terminal prediction."""
    optimizer = PredictiveCaptureOptimizer(
        PredictiveCaptureConfig(
            horizon_s=0.04,
            integration_step_s=0.001,
            duty_candidates=(-0.1, 0.0, 0.1),
        )
    )
    result = optimizer.optimize(
        PlantState(
            pendulum_position_rad=math.pi - math.radians(8.0),
            pendulum_velocity_rad_s=1.0,
            arm_velocity_rad_s=0.25,
        )
    )
    assert result.action.bridge_mode is BridgeMode.DRIVE
    assert result.action.duty in optimizer.config.duty_candidates
    assert result.duty_sequence[0] == result.action.duty
    assert math.isfinite(result.cost)
    assert all(math.isfinite(value) for value in result.terminal_state.as_array())


def test_predictive_capture_is_deterministic():
    """Identical state and model inputs must select identical command sequences."""
    config = PredictiveCaptureConfig(
        horizon_s=0.02,
        integration_step_s=0.001,
        duty_candidates=(-0.1, 0.0, 0.1),
    )
    optimizer = PredictiveCaptureOptimizer(config)
    state = PlantState(pendulum_position_rad=math.pi + 0.1)
    assert optimizer.optimize(state) == optimizer.optimize(state)


def test_predictive_capture_enforces_first_move_slew_limit():
    """Do not score an actuator command unavailable on the next release."""
    optimizer = PredictiveCaptureOptimizer(
        PredictiveCaptureConfig(
            horizon_s=0.02,
            integration_step_s=0.001,
            duty_candidates=(-0.2, -0.1, 0.0, 0.1, 0.2),
        )
    )
    result = optimizer.optimize(
        PlantState(
            pendulum_position_rad=math.pi - 0.2,
            pendulum_velocity_rad_s=2.0,
        ),
        previous_duty=0.0,
    )
    assert abs(result.action.duty) <= 0.1


def test_predictive_capture_sequence_is_hold_or_midpoint_reversal():
    """Keep the structured search library fixed and readily portable to C++."""
    optimizer = PredictiveCaptureOptimizer(
        PredictiveCaptureConfig(horizon_s=0.04, integration_step_s=0.001)
    )
    result = optimizer.optimize(
        PlantState(
            pendulum_position_rad=math.pi + 0.2,
            pendulum_velocity_rad_s=-2.0,
        )
    )
    assert len(result.duty_sequence) in (1, 2)
    if len(result.duty_sequence) == 2:
        assert result.duty_sequence[1] == -result.duty_sequence[0]


def test_predictive_capture_ensemble_reports_worst_member():
    """Keep every uncertainty prediction visible behind the selected action."""
    optimizer = PredictiveCaptureEnsembleOptimizer(
        PredictiveCaptureConfig(
            horizon_s=0.02,
            integration_step_s=0.001,
            duty_candidates=(-0.1, 0.0, 0.1),
        )
    )
    result = optimizer.optimize(PlantState(pendulum_position_rad=math.pi + 0.1))
    assert len(result.terminal_states) == 3
    assert len(result.member_costs) == 3
    assert result.worst_cost == max(result.member_costs)
