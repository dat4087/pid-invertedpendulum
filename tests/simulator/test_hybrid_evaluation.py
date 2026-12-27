"""End-to-end tests for simulation-only swing-up and balance handoff."""

import math

import numpy as np
import pytest
from pidpendulum.contracts import ControllerMode
from pidpendulum.simulator.balance_evaluation import load_upright_observer_config
from pidpendulum.simulator.hybrid_evaluation import (
    HybridEvaluationConfig,
    load_hybrid_config,
    load_hybrid_robustness_config,
    run_hybrid_evaluation,
    run_hybrid_robustness_evaluation,
)
from pidpendulum.simulator.hybrid_tuning import load_hybrid_tuning_axes


def test_versioned_nominal_hybrid_swings_up_captures_and_balances():
    """Require downward rest to reach stable BALANCE within current safety gates."""
    config = load_hybrid_config("config/hybrid/hybrid_nominal.yaml")
    assert config.plant_profile_path == "config/plant/restrained_decay_v1.yaml"
    observer = load_upright_observer_config("config/balance/upright_observer.yaml")
    summary, result, modes = run_hybrid_evaluation(config, observer)
    assert summary.accepted
    assert summary.final_mode == "BALANCE"
    assert summary.first_capture_time_s is not None
    assert summary.balance_entry_time_s > summary.first_capture_time_s
    assert summary.balance_duration_s >= config.minimum_balance_duration_s
    assert summary.final_upright_error_rad < math.radians(1.0)
    assert summary.peak_abs_modeled_current_a < 1.0
    assert (
        summary.peak_abs_pendulum_velocity_rad_s
        < config.maximum_pendulum_velocity_rad_s
    )
    assert ControllerMode.SWING_UP in modes
    assert ControllerMode.CAPTURE in modes
    assert modes[-1] is ControllerMode.BALANCE
    assert len(modes) == len(result.records)
    before_capture = [
        record
        for record in result.records
        if record.release_time_ns * 1e-9 < summary.first_capture_time_s
    ]
    pendulum_span = np.ptp(
        [record.true_state.pendulum_position_rad for record in before_capture]
    )
    arm_span = np.ptp([record.true_state.arm_position_rad for record in before_capture])
    # Prevent an eventual-but-pathological capture from again passing nominal:
    # the characterized tuning reaches upright without a complete pendulum turn
    # or a large accumulation of arm revolutions.
    assert summary.first_capture_time_s < 4.0
    assert pendulum_span < 2.0 * math.pi
    assert arm_span < 0.35 * 2.0 * math.pi


def test_first_powered_envelope_captures_with_reduced_swing_authority():
    """Qualify the exact 20% swing/40% balance split before hardware use."""
    config = load_hybrid_config("config/hybrid/hybrid_first_powered.yaml")
    observer = load_upright_observer_config("config/balance/upright_observer.yaml")
    summary, result, modes = run_hybrid_evaluation(
        config,
        observer,
        controller_implementation="native",
    )
    assert summary.accepted
    assert summary.balance_entry_time_s == pytest.approx(6.495)
    assert summary.peak_abs_pendulum_velocity_rad_s < 27.0
    assert summary.peak_abs_duty == pytest.approx(0.4)
    assert modes[-1] is ControllerMode.BALANCE
    assert "native-swing-up-balance-hybrid" in result.controller_id


def test_effective_v2_compensation_captures_and_balances_in_both_controllers():
    """Require Python/native v2 capture after identified Coulomb compensation."""
    config = load_hybrid_config("config/hybrid/hybrid_effective_v2.yaml")
    assert config.balance_pendulum_rate_gain_scale == pytest.approx(1.15)
    assert config.balance_steady_pendulum_rate_gain_scale == pytest.approx(1.15)
    assert config.capture_entry_pendulum_rate_rad_s == pytest.approx(3.5)
    assert config.capture_brake_gain == pytest.approx(0.0075)
    assert config.capture_coast_enabled
    assert config.capture_coast_timeout_s == pytest.approx(3.0)
    assert config.capture_coast_maximum_pendulum_rate_rad_s == pytest.approx(35.0)
    assert config.capture_coast_maximum_arm_rate_rad_s == pytest.approx(15.0)
    assert config.capture_minimum_upright_lead_time_s == pytest.approx(0.06)
    observer = load_upright_observer_config("config/balance/upright_observer.yaml")
    summaries = []
    for implementation in ("python", "native"):
        summary, _result, modes = run_hybrid_evaluation(
            config, observer, controller_implementation=implementation
        )
        summaries.append(summary)
        assert summary.accepted
        assert summary.first_capture_time_s == pytest.approx(8.495)
        assert summary.balance_duration_s >= config.minimum_balance_duration_s
        assert summary.final_upright_error_rad < config.maximum_final_upright_error_rad
        assert summary.peak_abs_modeled_current_a < config.maximum_peak_current_a
        assert modes[-1] is ControllerMode.BALANCE
    # Quantized nonlinear trajectories diverge slightly after a saturated
    # swing-up even with sample-level controller parity. Both implementations
    # must independently satisfy the 1-degree acceptance bound; retain a much
    # tighter cross-implementation diagnostic bound of 0.35 degree.
    assert abs(
        summaries[0].final_upright_error_rad - summaries[1].final_upright_error_rad
    ) < math.radians(0.35)


def test_hybrid_config_rejects_capture_hysteresis_reversal():
    """Prevent an exit boundary narrower than entry from causing mode chatter."""
    config = HybridEvaluationConfig(
        capture_entry_angle_rad=0.3,
        capture_exit_angle_rad=0.2,
    )
    try:
        config.validate()
    except ValueError as error:
        assert "exit bounds" in str(error)
    else:
        raise AssertionError("reversed capture hysteresis was accepted")


def test_versioned_hybrid_tuning_axes_preserve_selected_local_search():
    """Keep the documented motion-quality search reproducible and bounded."""
    axes = load_hybrid_tuning_axes("config/hybrid_tuning/hybrid_tuning.yaml")
    assert axes.swing_energy_gain == (0.25, 0.4, 0.5, 0.6, 0.75)
    assert axes.startup_duty == (0.06,)
    assert axes.swing_arm_velocity_gain == (0.005, 0.01, 0.02)


def test_hybrid_robustness_sweep_preserves_identity_and_nominal_acceptance():
    """Protect fixed-controller case order and the nominal end-to-end baseline.

    Individual adverse cases are sensitivity evidence and are not required to
    pass. The nominal case must remain accepted, while stable identities allow
    failures to be compared without relying on incidental tuple positions.
    """
    config = load_hybrid_config("config/hybrid/hybrid_nominal.yaml")
    observer = load_upright_observer_config("config/balance/upright_observer.yaml")
    robustness = load_hybrid_robustness_config(
        "config/hybrid_robustness/hybrid_robustness.yaml"
    )
    summaries = run_hybrid_robustness_evaluation(config, observer, robustness)
    assert tuple(summary.case_id for summary in summaries) == tuple(
        case.case_id for case in robustness.cases
    )
    assert summaries[0].case_id == "nominal"
    assert summaries[0].hybrid.accepted
