"""Verify frozen scalar rollout coverage, regeneration, and invalid input handling."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import pytest
from pidpendulum.rollout.reference import (
    RolloutValidationError,
    rank_candidates,
    validate_scenario,
    verify_fixture_document,
)

ROOT = Path(__file__).parents[2]
FIXTURE_PATH = ROOT / "tests" / "fixtures" / "rollout" / "scalar_binary64_v1.json"
GENERATOR_PATH = ROOT / "tools" / "generate_rollout_reference.py"


def _load_generator():
    """Load the repository generator without making ``tools`` a runtime package."""
    spec = importlib.util.spec_from_file_location(
        "rollout_fixture_generator", GENERATOR_PATH
    )
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_frozen_fixture_replays_all_required_categories():
    """Protect named mode, sign, variation, boundary, wrap, reversal, and drift cases."""
    fixture = json.loads(FIXTURE_PATH.read_text())
    identities = {case["input"]["scenario_id"] for case in fixture["scenarios"]}
    required = {
        "downward-rest-coast",
        "downward-rest-standby",
        "upright-rest-coast",
        "positive-drive",
        "negative-drive",
        "positive-motion-brake",
        "negative-motion-coast",
        "slew-reversal",
        "varying-voltage-drive",
        "varied-arm-inertia",
        "positive-wrap-crossing",
        "negative-wrap-crossing",
        "capture-inclusive-equality",
        "capture-dwell-reset",
        "reversal-sequence",
        "accumulating-drift",
    }
    assert identities == required
    verify_fixture_document(fixture)


def test_generator_is_byte_identical_to_frozen_fixture():
    """Prevent hand editing or nondeterministic regeneration of expected outputs."""
    generator = _load_generator()
    regenerated = (
        json.dumps(
            generator.generate_fixture(), indent=2, sort_keys=True, allow_nan=False
        )
        + "\n"
    )
    assert regenerated.encode() == FIXTURE_PATH.read_bytes()


def test_fixture_distinguishes_input_and_rollout_batch_shapes():
    """Freeze the ordered batch and time axes instead of overloading one shape name."""
    fixture = json.loads(FIXTURE_PATH.read_text())
    assert fixture["shapes"] == {
        "scalar_input_state": [4],
        "batch_input_states": ["batch", 4],
        "scalar_rollout_states": ["time", 4],
        "batch_rollout_states": ["batch", "time", 4],
    }

    fixture["shapes"]["batch_rollout_states"] = ["time", "batch", 4]
    with pytest.raises(AssertionError, match="shape contract"):
        verify_fixture_document(fixture)


def test_invalid_cases_remain_rejected_for_the_named_reason():
    """Keep shape, timing, parameter, range, NaN, and infinity failures explicit."""
    generator = _load_generator()
    fixture = generator.generate_fixture()
    assert {case["case_id"] for case in fixture["invalid_cases"]} == {
        "wrong-state-shape",
        "fractional-timing",
        "negative-parameter",
        "duty-out-of-range",
        "nan-state",
        "infinite-voltage",
    }
    base = generator._scenario(
        "bad", [0.0, 0.0, 0.0, 0.0], [generator._action("coast")]
    )
    base["state_order"] = list(reversed(base["state_order"]))
    with pytest.raises(RolloutValidationError, match="state_order"):
        validate_scenario(base)


def test_candidate_ties_are_lexical_inside_tolerance():
    """Ensure scheduling or insertion order cannot alter equal-cost selection."""
    assert rank_candidates([("b", 1.0), ("a", 1.0 + 1e-10)], 1e-9) == ["a", "b"]
