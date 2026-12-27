"""Focused tests for offline reach-set capture trajectory optimization."""

import dataclasses
import math

from pidpendulum.capture_trajectory_optimization import (
    CaptureTrajectoryEnsembleOptimizer,
    CaptureTrajectoryOptimizationConfig,
    CaptureTrajectoryOptimizer,
)
from pidpendulum.predictive_capture import PredictiveCaptureOptimizer
from pidpendulum.simulator.mechanics import PlantState


def test_capture_trajectory_rejects_fractional_segment_ticks():
    """Keep offline rollout timing deterministic and control-period aligned."""
    config = CaptureTrajectoryOptimizationConfig(segment_duration_s=0.101)
    try:
        config.validate()
    except ValueError as error:
        assert "exact control periods" in str(error)
    else:
        raise AssertionError("fractional capture segment was accepted")


def test_capture_trajectory_scores_best_state_not_forced_endpoint():
    """A trajectory already reaching upright must retain that earlier state."""
    optimizer = CaptureTrajectoryOptimizer(
        CaptureTrajectoryOptimizationConfig(
            segment_count=1,
            segment_duration_s=0.02,
            population_size=1,
            maximum_iterations=0,
        )
    )
    state = PlantState(pendulum_position_rad=math.pi)
    objective, best_time_s, best_state, window_inside = optimizer.rollout(
        state, 7.4, [0.0]
    )
    assert math.isfinite(objective)
    assert best_time_s > 0.0
    assert optimizer._inside_capture_box(best_state)
    assert window_inside


def test_capture_violation_distinguishes_hard_rate_limit():
    """Ensure a slight rate miss cannot be classified as LQR-admissible."""
    optimizer = CaptureTrajectoryOptimizer()
    inside = PlantState(
        pendulum_position_rad=math.pi,
        pendulum_velocity_rad_s=optimizer.config.capture_pendulum_rate_rad_s,
    )
    outside = dataclasses.replace(
        inside,
        pendulum_velocity_rad_s=(1.01 * optimizer.config.capture_pendulum_rate_rad_s),
    )
    assert optimizer._capture_violation(inside) == 0.0
    assert optimizer._capture_violation(outside) > 0.0


def test_capture_trajectory_accepts_explicit_perturbed_plant():
    """Preserve parameter provenance when generating policy expansion data."""
    nominal = PredictiveCaptureOptimizer().plant_parameters
    perturbed = dataclasses.replace(
        nominal,
        pendulum_pivot_inertia_kg_m2=(1.1 * nominal.pendulum_pivot_inertia_kg_m2),
    )
    optimizer = CaptureTrajectoryOptimizer(
        CaptureTrajectoryOptimizationConfig(
            segment_count=1,
            segment_duration_s=0.02,
            population_size=1,
            maximum_iterations=0,
        ),
        plant_parameters=perturbed,
    )
    assert optimizer.plant_parameters == perturbed


def test_capture_ensemble_reports_every_member():
    """Keep worst-case optimization outcomes explicit rather than averaged."""
    nominal = PredictiveCaptureOptimizer().plant_parameters
    ensemble = CaptureTrajectoryEnsembleOptimizer(
        (nominal, nominal),
        CaptureTrajectoryOptimizationConfig(
            segment_count=1,
            segment_duration_s=0.02,
            population_size=1,
            maximum_iterations=0,
        ),
    )
    result = ensemble.optimize(PlantState(pendulum_position_rad=math.pi), 7.4)
    assert len(result.member_results) == 2
    assert all(member.reaches_capture_box for member in result.member_results)
