"""Nonlinear, sensor-in-loop acceptance tests for local upright balance."""

from pidpendulum.simulator.balance_evaluation import (
    BalanceEvaluationConfig,
    BalanceRobustnessCase,
    load_balance_config,
    load_balance_robustness_config,
    run_balance_evaluation,
    run_balance_robustness_evaluation,
)


def test_nominal_capture_region_settles_without_abort():
    """Require the versioned nominal tuning to recover every 1--15 degree case."""
    summaries = run_balance_evaluation()
    assert [item.initial_offset_deg for item in summaries] == [1, 2, 5, 10, 15]
    assert all(not item.aborted for item in summaries)
    assert all(item.settled for item in summaries)
    assert all(item.final_upright_error_rad < 0.005 for item in summaries)
    assert all(item.peak_abs_modeled_current_a < 1.0 for item in summaries)


def test_versioned_nominal_configuration_reproduces_defaults():
    """Keep the reviewed YAML artifact connected to the executable evaluation."""
    config = load_balance_config("config/balance/upright_lqr_nominal.yaml")
    assert config == BalanceEvaluationConfig()


def test_versioned_robustness_configuration_has_unique_reviewed_cases():
    """Keep the executable sensitivity matrix connected to its reviewed YAML."""
    config = load_balance_robustness_config(
        "config/balance/upright_lqr_robustness.yaml"
    )
    assert config.schema_version == 1
    assert config.signed_offsets_deg == (-15.0, -5.0, 5.0, 15.0)
    assert len(config.cases) == 16
    assert config.cases[-1].case_id == "combined-adverse"


def test_signed_nominal_case_settles_but_two_tick_delay_exposes_boundary():
    """Protect signed recovery and retain evidence that 10 ms delay is unsafe."""
    config = BalanceEvaluationConfig(initial_offsets_deg=(5.0,))
    results = run_balance_robustness_evaluation(
        config,
        (
            BalanceRobustnessCase(case_id="nominal"),
            BalanceRobustnessCase(case_id="delay", observation_delay_ticks=2),
        ),
        (-5.0, 5.0),
    )
    nominal = [item for item in results if item.case_id == "nominal"]
    delayed = [item for item in results if item.case_id == "delay"]
    assert all(item.balance.settled and not item.balance.aborted for item in nominal)
    assert all(not item.balance.settled for item in delayed)


def test_balance_evaluation_rejects_nonlocal_or_duplicate_offsets():
    """Keep capture-region claims inside the controller's strict exit boundary."""
    for offsets in ((1.0, 1.0), (25.0,)):
        config = BalanceEvaluationConfig(initial_offsets_deg=offsets)
        try:
            config.validate()
        except ValueError:
            pass
        else:
            raise AssertionError("invalid capture offsets were accepted")
