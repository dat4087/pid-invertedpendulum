"""Protect the pre-outcome S002 qualification protocol and custody boundary."""

from __future__ import annotations

import copy
from pathlib import Path

import jsonschema
import pytest
import yaml
from pidpendulum.dataset_qualification.protocol import (
    QualificationProtocolError,
    assign_group_roles,
    canonical_sha256,
    load_mapping,
    validate_coverage_evidence,
    validate_group_assignments,
    validate_protocol,
    validate_qualification_decision,
    validate_window_candidate,
)

ROOT = Path(__file__).parents[2]
PROTOCOL_PATH = ROOT / "config/datasets/s002_qualification_protocol.yaml"
SCHEMA_PATH = ROOT / "config/schemas/dataset_qualification.schema.json"


def _documents() -> tuple[dict, dict]:
    """Return independent mutable protocol and schema values for mutation tests."""
    return load_mapping(PROTOCOL_PATH), load_mapping(SCHEMA_PATH)


def test_committed_protocol_validates_with_exact_s001_inputs():
    """Bind the candidate rubric to the reviewed metadata without opening telemetry."""
    protocol, schema = _documents()
    validate_protocol(protocol, schema, root=ROOT)
    assert protocol["s001_boundary"]["source_count"] == 401
    assert protocol["s001_boundary"]["related_group_count"] == 23


def test_protocol_identity_and_serialization_are_deterministic():
    """Prevent mapping order or repeated parsing from changing protocol identity."""
    first, _ = _documents()
    second = yaml.safe_load(yaml.safe_dump(first, sort_keys=False))
    assert canonical_sha256(first) == canonical_sha256(second)
    assert yaml.safe_dump(first, sort_keys=False) == yaml.safe_dump(
        second, sort_keys=False
    )


@pytest.mark.parametrize(
    "mutation, message",
    [
        (
            lambda value: value["required_semantics"]["causal_inputs"].remove(
                "battery_voltage_sequence"
            ),
            "causal input",
        ),
        (
            lambda value: value["required_semantics"][
                "full_claim_input_provenance"
            ].update(battery_voltage_sequence=["assumed"]),
            "measured battery",
        ),
        (
            lambda value: value["grouping_and_splits"][
                "permitted_existing_roles"
            ].append("holdout"),
            "cannot be assigned holdout",
        ),
        (
            lambda value: value["prediction_horizons"][1].update(duration_s=0.095),
            "prediction horizons",
        ),
        (
            lambda value: value["window_rules"].update(interpolation_allowed=True),
            "cannot interpolate",
        ),
    ],
)
def test_semantic_mutations_are_rejected(mutation, message):
    """Reject causal, provenance, custody, timing, and derivation weakening."""
    protocol, schema = _documents()
    mutation(protocol)
    with pytest.raises(QualificationProtocolError, match=message):
        validate_protocol(protocol, schema)


def test_overlapping_regime_and_action_edges_are_rejected():
    """Require every shared boundary to belong to exactly one named region or bin."""
    protocol, schema = _documents()
    protocol["regimes"]["capture"]["lower_inclusive"] = True
    with pytest.raises(QualificationProtocolError, match="shared regime edge"):
        validate_protocol(protocol, schema)

    protocol, schema = _documents()
    protocol["action_coverage"]["absolute_duty_bins"][2]["lower_inclusive"] = False
    with pytest.raises(QualificationProtocolError, match="shared action edge"):
        validate_protocol(protocol, schema)


def test_missing_or_changed_frozen_input_is_rejected(tmp_path):
    """A named S001 label cannot replace exact artifact identity and availability."""
    protocol, schema = _documents()
    protocol["s001_boundary"]["frozen_inputs"].pop(
        "config/datasets/source_archive.yaml"
    )
    with pytest.raises(QualificationProtocolError, match="identity set"):
        validate_protocol(protocol, schema)

    protocol, schema = _documents()
    fake_root = tmp_path / "repo"
    fake_root.mkdir()
    with pytest.raises(QualificationProtocolError, match="hash differs"):
        validate_protocol(protocol, schema, root=fake_root)


def test_nonfinite_threshold_and_unknown_schema_version_are_rejected():
    """Reject nonportable numerics and readers that do not understand the version."""
    protocol, schema = _documents()
    protocol["quality_thresholds"]["maximum_p99_absolute_timing_error_s"] = float("nan")
    with pytest.raises(QualificationProtocolError, match="must be finite"):
        validate_protocol(protocol, schema)

    protocol, schema = _documents()
    protocol["schema_version"] = 999
    with pytest.raises(jsonschema.ValidationError):
        validate_protocol(protocol, schema)


def test_reduced_and_failed_decisions_cannot_hide_unknown_statuses():
    """Freeze the complete full/reduced/failed decision vocabulary before outcomes."""
    protocol, schema = _documents()
    reduced = copy.deepcopy(protocol)
    assert "reduced" in reduced["decisions"]["statuses"]
    assert "QualifiedForReducedRegimes" in reduced["decisions"]["sprint_dispositions"]
    assert "failed" in reduced["decisions"]["statuses"]

    protocol["decisions"]["statuses"].append("borderline-pass")
    with pytest.raises(QualificationProtocolError, match="statuses differ"):
        validate_protocol(protocol, schema)


def _window() -> dict:
    """Return one complete synthetic 100 ms derived-window contract value."""
    return {
        "source_id": "source-a",
        "source_sha256": "a" * 64,
        "related_group_id": "group-a",
        "plant_scope": "pendulum-attached",
        "initial_record_index": 10,
        "final_record_index": 30,
        "history_record_indices": [6, 7, 8, 9, 10],
        "horizon_interval_count": 20,
        "sample_period_s": 0.005,
        "crossed_boundaries": [],
        "all_samples_valid": True,
        "regime": "capture",
        "regime_crossing": False,
        "input_provenance": {
            "initial_state_history": "measured",
            "state_validity_history": "derived",
            "motor_action_sequence": "applied",
            "bridge_mode_sequence": "applied",
            "battery_voltage_sequence": "measured",
            "physical_parameters": "measured",
        },
        "target_representation": "absolute-future-state",
        "target_outputs": [
            "arm_position_rad",
            "pendulum_position_rad",
            "arm_velocity_rad_s",
            "pendulum_velocity_rad_s",
        ],
        "calibration_scope": "calibrated-si",
    }


def _decision(status: str = "qualified") -> dict:
    """Return one exact qualification tuple for synthetic contract testing."""
    return {
        "status": status,
        "failure_codes": [] if status == "qualified" else ["voltage-coverage"],
        "regime": "capture",
        "plant_scope": "pendulum-attached",
        "outputs": [
            "arm_position_rad",
            "pendulum_position_rad",
            "arm_velocity_rad_s",
            "pendulum_velocity_rad_s",
        ],
        "horizon": "short-horizon-100ms",
        "voltage_scope": "measured-variable-voltage",
        "action_scope": "both-signs-three-nonzero-bins",
        "direction_scope": "negative-and-positive",
        "calibration_scope": "calibrated-si",
        "validation_availability": "independent-validation",
    }


def test_window_contract_rejects_gap_reset_group_and_history_crossings():
    """Make the full-history/full-horizon no-cross rule executable before WS03."""
    valid = _window()
    validate_window_candidate(valid)
    for boundary in ("gap", "reset", "related_group", "invalid_interval"):
        invalid = copy.deepcopy(valid)
        invalid["crossed_boundaries"] = [boundary]
        with pytest.raises(QualificationProtocolError, match="forbidden boundary"):
            validate_window_candidate(invalid)

    invalid = copy.deepcopy(valid)
    invalid["regime"] = "almost-capture"
    with pytest.raises(QualificationProtocolError, match="regime"):
        validate_window_candidate(invalid)
    invalid = copy.deepcopy(valid)
    invalid["input_provenance"]["motor_action_sequence"] = "commanded"
    with pytest.raises(QualificationProtocolError, match="provenance value"):
        validate_window_candidate(invalid)

    raw = copy.deepcopy(valid)
    raw["target_representation"] = "raw-coordinate-delta"
    raw["target_outputs"] = ["arm_count_delta", "pendulum_adc_delta"]
    raw["calibration_scope"] = "uncalibrated-raw-coordinate-only"
    validate_window_candidate(raw)
    raw["target_outputs"] = ["arm_position_rad"]
    with pytest.raises(QualificationProtocolError, match="target representation"):
        validate_window_candidate(raw)


def test_group_assignments_reject_leakage_and_existing_holdout():
    """Represent and reject both required custody attacks directly."""
    base = {
        "related_group_id": "group-a",
        "role": "fit",
        "inspection_state": "inspected",
    }
    with pytest.raises(QualificationProtocolError, match="multiple roles"):
        validate_group_assignments([base, {**base, "role": "validation"}])
    with pytest.raises(QualificationProtocolError, match="role is prohibited"):
        validate_group_assignments([{**base, "role": "holdout"}])


def test_coverage_recalculates_measured_voltage_and_independent_groups():
    """Do not trust an aggregate label that counts assumed voltage or duplicate groups."""
    protocol, _ = _documents()
    evidence = {
        "window_count": 10,
        "independent_group_ids": [f"group-{index}" for index in range(5)],
        "voltage_provenance": ["measured"] * 9 + ["assumed"],
    }
    validate_coverage_evidence(evidence, protocol)
    evidence["voltage_provenance"] = ["measured"] * 8 + ["assumed"] * 2
    with pytest.raises(QualificationProtocolError, match="measured voltage"):
        validate_coverage_evidence(evidence, protocol)


def test_decision_contract_rejects_silent_reduced_scope_broadening():
    """Require every full/reduced/failed tuple to retain all frozen dimensions."""
    validate_qualification_decision(_decision())
    reduced = _decision("reduced")
    reduced["voltage_scope"] = "fixed-or-assumed-voltage"
    validate_qualification_decision(reduced)
    broadened = copy.deepcopy(reduced)
    broadened.pop("calibration_scope")
    with pytest.raises(QualificationProtocolError, match="dimensions differ"):
        validate_qualification_decision(broadened)
    broadened = copy.deepcopy(reduced)
    broadened["voltage_scope"] = "all-voltage-generalization"
    with pytest.raises(QualificationProtocolError, match="voltage_scope"):
        validate_qualification_decision(broadened)


def test_decisions_constrain_scopes_failure_codes_and_raw_targets():
    """Keep topology and every reduced claim dimension machine-readable."""
    for field, value, message in (
        ("action_scope", "anything-observed", "action scope"),
        ("direction_scope", "mostly-forward", "direction scope"),
    ):
        invalid = _decision("reduced")
        invalid[field] = value
        with pytest.raises(QualificationProtocolError, match=message):
            validate_qualification_decision(invalid)
    invalid = _decision("reduced")
    invalid["failure_codes"] = ["invented-failure"]
    with pytest.raises(QualificationProtocolError, match="failure code"):
        validate_qualification_decision(invalid)

    raw = _decision("reduced")
    raw["failure_codes"] = ["calibration-absent"]
    raw["calibration_scope"] = "uncalibrated-raw-coordinate-only"
    raw["outputs"] = ["arm_count_delta", "pendulum_adc_delta"]
    validate_qualification_decision(raw)
    mislabeled = copy.deepcopy(raw)
    mislabeled["calibration_scope"] = "calibrated-si"
    with pytest.raises(QualificationProtocolError, match="must use SI targets"):
        validate_qualification_decision(mislabeled)

    detached = _decision("reduced")
    detached["regime"] = "motor-arm-characterization"
    detached["plant_scope"] = "pendulum-detached"
    validate_qualification_decision(detached)
    detached["plant_scope"] = "pendulum-attached"
    with pytest.raises(QualificationProtocolError, match="plant scope"):
        validate_qualification_decision(detached)


def test_seeded_group_assignment_has_exact_roles_and_is_order_independent():
    """Turn the split seed into one executable ordering and role-count algorithm."""
    protocol, _ = _documents()
    groups = [f"group-{index}" for index in range(8)]
    first = assign_group_roles(groups, protocol)
    second = assign_group_roles(list(reversed(groups)), protocol)
    assert first == second
    assert [item["role"] for item in first].count("validation") == 1
    assert [item["role"] for item in first].count("development") == 1
    assert [item["role"] for item in first].count("fit") == 6
    validate_group_assignments(first)


@pytest.mark.parametrize(
    "mutation, message",
    [
        (
            lambda value: value["window_rules"].update(maximum_gap_periods=99),
            "maximum gap",
        ),
        (
            lambda value: value["action_coverage"].update(
                minimum_windows_per_required_sign_bin=1
            ),
            "action coverage",
        ),
        (
            lambda value: value["grouping_and_splits"].update(assignment_seed=7),
            "split rule",
        ),
        (
            lambda value: value["calibration"].update(
                required_for_physical_coordinate_claim=False
            ),
            "calibration rule",
        ),
        (
            lambda value: value["voltage_coverage"].update(
                reduced_scope_without_threshold="all-voltage-generalization"
            ),
            "voltage scope",
        ),
        (
            lambda value: value["decisions"]["reduced_claim_dimensions"].remove(
                "calibration_scope"
            ),
            "reduced claim dimensions",
        ),
    ],
)
def test_every_reviewed_consequential_mutation_is_rejected(mutation, message):
    """Require a new reviewed protocol revision for every consequential rule edit."""
    protocol, schema = _documents()
    mutation(protocol)
    with pytest.raises(QualificationProtocolError, match=message):
        validate_protocol(protocol, schema)
