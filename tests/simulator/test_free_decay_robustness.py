"""Tests for deterministic automated free-decay robustness evaluation."""

from pathlib import Path

from pidpendulum.simulator.free_decay_robustness import (
    build_cases,
    load_profiles,
    run_case,
)


def _profiles():
    """Load maintained profiles relative to this test rather than caller state."""
    repository = Path(__file__).parents[2]
    return load_profiles(
        repository / "config/arm_excitation/free_decay_v1.yaml",
        repository / "config/arm_excitation_robustness/free_decay_v1.yaml",
    )


def test_case_matrix_is_balanced_and_contains_interaction_corners():
    """Require both trajectory directions for every deterministic perturbation."""
    _excitation, robustness = _profiles()
    cases = build_cases(robustness)
    assert len(cases) == 36
    assert sum(case.excursion_sign > 0 for case in cases) == 18
    assert sum(case.excursion_sign < 0 for case in cases) == 18
    assert any("low-authority-heavy" in case.case_id for case in cases)
    assert any("high-authority-light" in case.case_id for case in cases)


def test_nominal_positive_case_meets_return_and_excitation_acceptance():
    """Protect the maintained profile's nominal nonlinear qualification result."""
    excitation, robustness = _profiles()
    case = next(
        case for case in build_cases(robustness) if case.case_id == "nominal-pos"
    )
    result = run_case(case, excitation, robustness)
    assert result.accepted
    assert not result.controller_aborted
    assert result.final_phase == 2
