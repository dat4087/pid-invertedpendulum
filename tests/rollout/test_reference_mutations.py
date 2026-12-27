"""Prove frozen fixtures detect semantic changes rather than only file corruption."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from pidpendulum.rollout.reference import verify_fixture_document

FIXTURE_PATH = (
    Path(__file__).parents[2]
    / "tests"
    / "fixtures"
    / "rollout"
    / "scalar_binary64_v1.json"
)


def _fixture() -> dict:
    """Return an isolated mutable fixture for one deliberate semantic mutation."""
    return json.loads(FIXTURE_PATH.read_text())


def test_state_order_mutation_fails():
    """Catch coordinate permutations that preserve array length but change meaning."""
    fixture = _fixture()
    fixture["state_order"][0], fixture["state_order"][1] = (
        fixture["state_order"][1],
        fixture["state_order"][0],
    )
    with pytest.raises(AssertionError, match="state order"):
        verify_fixture_document(fixture)


def test_action_sign_mutation_fails():
    """Catch a motor polarity change even when the expected outputs remain finite."""
    fixture = _fixture()
    case = next(
        case
        for case in fixture["scenarios"]
        if case["input"]["scenario_id"] == "positive-drive"
    )
    case["input"]["actions"][0]["duty"] *= -1.0
    with pytest.raises(AssertionError):
        verify_fixture_document(fixture)


def test_one_step_timing_mutation_fails():
    """Catch hidden control-delay changes that alter integration duration."""
    fixture = _fixture()
    case = next(
        case
        for case in fixture["scenarios"]
        if case["input"]["scenario_id"] == "positive-drive"
    )
    case["input"]["control_period_s"] = 0.00475
    with pytest.raises(AssertionError):
        verify_fixture_document(fixture)


def test_objective_term_mutation_fails():
    """Catch omitted or altered cost terms that state-only comparisons would miss."""
    fixture = _fixture()
    fixture["scenarios"][0]["expected"]["objective"]["control_effort"] += 0.1
    with pytest.raises(AssertionError):
        verify_fixture_document(fixture)


def test_terminal_classification_mutation_fails():
    """Catch a discrete capture decision change even within numeric tolerance."""
    fixture = _fixture()
    case = next(
        case
        for case in fixture["scenarios"]
        if case["input"]["scenario_id"] == "capture-inclusive-equality"
    )
    case["expected"]["terminal_classification"] = "not_captured"
    case["expected"]["capture"]["captured"] = False
    with pytest.raises(AssertionError):
        verify_fixture_document(fixture)
