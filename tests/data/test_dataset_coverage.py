"""Protect S002 coverage arithmetic, scope limits, and group custody decisions."""

from __future__ import annotations

import copy
from pathlib import Path

import pytest
from pidpendulum.dataset_qualification.coverage import (
    CoverageError,
    _decision_evidence,
    _new_observation,
    build_summary,
    generate_summary,
)
from pidpendulum.dataset_qualification.protocol import (
    load_mapping,
    validate_group_assignments,
    validate_qualification_decision,
)

ROOT = Path(__file__).parents[2]
PROTOCOL_PATH = ROOT / "config/datasets/s002_qualification_protocol.yaml"
SCHEMA_PATH = ROOT / "config/schemas/dataset_qualification.schema.json"
AUDIT_PATH = ROOT / "config/datasets/s002_annotated_windows.yaml"
SUMMARY_PATH = ROOT / "config/datasets/s002_qualification_summary.yaml"


def _protocol() -> dict:
    """Load an independent mutable copy of the frozen threshold document."""
    return load_mapping(PROTOCOL_PATH)


def _populated_observation(group_count: int = 6, windows_per_group: int = 100) -> dict:
    """Construct synthetic counters that pass count, direction, bin, and voltage gates."""
    observed = _new_observation()
    for group_index in range(group_count):
        group = f"group-{group_index}"
        observed["group_window_counts"][group] = windows_per_group
        observed["window_count"] += windows_per_group
        for sign in ("negative", "positive"):
            observed["direction_groups"][sign].add(group)
            observed["direction_window_counts"][sign] += 50
            for duty_bin in ("low", "medium", "high"):
                observed["sign_bin_window_counts"][(sign, duty_bin)] += 25
        observed["voltage_sequence_provenance_counts"]["measured"] += windows_per_group
        for voltage_bin in (14, 15, 16):
            observed["initial_voltage_bins"][voltage_bin] += 1
        observed["parameter_provenance_counts"]["derived"] += windows_per_group
    return observed


def _missingness(group_count: int = 6, fraction: float = 0.0) -> dict:
    """Build exact synthetic group missingness for both target contracts."""
    return {
        f"group-{index}": {
            contract: {"missing_fraction": fraction}
            for contract in ("calibrated-si", "uncalibrated-raw-coordinate-only")
        }
        for index in range(group_count)
    }


def test_committed_summary_is_exactly_reproducible_and_protocol_valid():
    """Bind all 60 claim slices to deterministic generation and exact tuple validation."""
    generated = generate_summary(PROTOCOL_PATH, SCHEMA_PATH, AUDIT_PATH)
    committed = load_mapping(SUMMARY_PATH)
    assert generated == committed
    assert committed["decision_count"] == len(committed["decisions"]) == 60
    assert {item["decision"]["status"] for item in committed["decisions"]} == {"failed"}
    assert committed["restricted_passing_tuples"] == []
    for item in committed["decisions"]:
        validate_qualification_decision(item["decision"])


def test_group_assignments_are_indivisible_inspected_and_never_holdout():
    """Prevent sample-rich acquisitions from leaking across dataset split roles."""
    summary = load_mapping(SUMMARY_PATH)
    assignments = summary["group_assignments"]
    validate_group_assignments(assignments)
    assert (
        len(assignments)
        == len({item["related_group_id"] for item in assignments})
        == 23
    )
    assert all(item["inspection_state"] == "inspected" for item in assignments)
    assert all(item["role"] != "holdout" for item in assignments)
    assert summary["untouched_holdout_present"] is False


def test_large_sample_count_cannot_substitute_for_independent_groups():
    """Fail a million-window observation when it comes from only one related group."""
    observed = _populated_observation(group_count=1, windows_per_group=1_000_000)
    evidence, failures = _decision_evidence(
        observed,
        _protocol(),
        {"group-0": 100_000},
        _missingness(group_count=1),
        "uncalibrated-raw-coordinate-only",
        {"group-0": "validation"},
        dynamic=True,
    )
    assert evidence["nonoverlapping_windows"]["passed"] is True
    assert evidence["independent_groups"]["passed"] is False
    assert "insufficient-groups" in failures


def test_initial_or_assumed_voltage_cannot_satisfy_sequence_provenance():
    """Reject a measured-voltage claim without every causal sequence sample audited."""
    observed = _populated_observation()
    observed["voltage_sequence_provenance_counts"].clear()
    observed["voltage_sequence_provenance_counts"]["assumed"] = observed["window_count"]
    evidence, failures = _decision_evidence(
        observed,
        _protocol(),
        {f"group-{index}": 100_000 for index in range(6)},
        _missingness(),
        "uncalibrated-raw-coordinate-only",
        {"group-0": "validation"},
        dynamic=True,
    )
    assert evidence["measured_voltage_sequence_fraction"]["actual"] == 0.0
    assert evidence["measured_voltage_sequence_fraction"]["passed"] is False
    assert "voltage-provenance" in failures


def test_direction_action_and_threshold_edges_are_applied_without_rounding():
    """Require both signs, three populated bins, and inclusive count thresholds."""
    observed = _populated_observation()
    protocol = _protocol()
    timing = {f"group-{index}": 500_000 for index in range(6)}
    roles = {"group-0": "validation"}
    evidence, failures = _decision_evidence(
        observed,
        protocol,
        timing,
        _missingness(),
        "uncalibrated-raw-coordinate-only",
        roles,
        dynamic=True,
    )
    assert evidence["direction_groups"]["passed"] is True
    assert evidence["action_coverage"]["passed"] is True
    assert evidence["group_p99_timing_error_ns"]["passed"] is True
    assert "missing-direction" not in failures
    assert "missing-action-coverage" not in failures

    observed["direction_groups"]["negative"].clear()
    observed["sign_bin_window_counts"][("negative", "medium")] = 24
    timing["group-1"] = 500_001
    evidence, failures = _decision_evidence(
        observed,
        protocol,
        timing,
        _missingness(fraction=0.010001),
        "uncalibrated-raw-coordinate-only",
        roles,
        dynamic=True,
    )
    assert evidence["direction_groups"]["passed"] is False
    assert evidence["action_coverage"]["passed"] is False
    assert evidence["group_p99_timing_error_ns"]["passed"] is False
    assert evidence["maximum_missing_required_fraction_per_group"]["passed"] is False
    assert {"missing-direction", "missing-action-coverage", "timing-quality"}.issubset(
        failures
    )
    assert "missingness" in failures


def test_absent_calibration_never_becomes_a_calibrated_or_aggregate_pass():
    """Keep raw-delta restrictions visible and prohibit a widened SI success claim."""
    summary = load_mapping(SUMMARY_PATH)
    assert all(
        "calibration-absent" in item["decision"]["failure_codes"]
        for item in summary["decisions"]
    )
    raw = next(
        item["decision"]
        for item in summary["decisions"]
        if item["decision"]["outputs"] == ["arm_count_delta"]
    )
    assert raw["calibration_scope"] == "uncalibrated-raw-coordinate-only"

    broadened = copy.deepcopy(raw)
    broadened["status"] = "qualified"
    broadened["failure_codes"] = []
    with pytest.raises(ValueError, match="full qualification"):
        validate_qualification_decision(broadened)


def test_changed_protocol_binding_blocks_coverage_reuse():
    """A WS03 artifact cannot be silently evaluated under another protocol identity."""
    audit = load_mapping(AUDIT_PATH)
    audit["protocol_canonical_sha256"] = "0" * 64
    with pytest.raises(CoverageError, match="protocol identity differs"):
        build_summary(audit, _protocol())
