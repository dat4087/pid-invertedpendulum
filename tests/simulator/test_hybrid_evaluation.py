"""End-to-end tests for simulation-only swing-up and balance handoff."""

import math

from pidpendulum.contracts import ControllerMode
from pidpendulum.simulator.balance_evaluation import load_upright_observer_config
from pidpendulum.simulator.hybrid_evaluation import (
    HybridEvaluationConfig,
    load_hybrid_config,
    run_hybrid_evaluation,
)


def test_versioned_nominal_hybrid_swings_up_captures_and_balances():
    """Require downward rest to reach stable BALANCE within current safety gates."""
    config = load_hybrid_config("config/hybrid/hybrid_nominal.yaml")
    observer = load_upright_observer_config("config/balance/upright_observer.yaml")
    summary, result, modes = run_hybrid_evaluation(config, observer)
    assert summary.accepted
    assert summary.final_mode == "BALANCE"
    assert summary.first_capture_time_s is not None
    assert summary.balance_entry_time_s > summary.first_capture_time_s
    assert summary.balance_duration_s >= config.minimum_balance_duration_s
    assert summary.final_upright_error_rad < math.radians(1.0)
    assert summary.peak_abs_modeled_current_a < 1.0
    assert ControllerMode.SWING_UP in modes
    assert ControllerMode.CAPTURE in modes
    assert modes[-1] is ControllerMode.BALANCE
    assert len(modes) == len(result.records)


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
