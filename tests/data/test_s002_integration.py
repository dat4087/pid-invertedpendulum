"""Protect the integrated S002 disposition, gap plan, and future holdout custody."""

from __future__ import annotations

import collections
from pathlib import Path

import yaml
from pidpendulum.dataset_qualification.coverage import generate_summary, sha256_file
from pidpendulum.dataset_qualification.protocol import load_mapping

ROOT = Path(__file__).parents[2]
PROTOCOL_PATH = ROOT / "config/datasets/s002_qualification_protocol.yaml"
SCHEMA_PATH = ROOT / "config/schemas/dataset_qualification.schema.json"
AUDIT_PATH = ROOT / "config/datasets/s002_annotated_windows.yaml"
SUMMARY_PATH = ROOT / "config/datasets/s002_qualification_summary.yaml"
INVENTORY_PATH = ROOT / "config/datasets/source_inventory.yaml"
MATRIX_PATH = ROOT / "config/experiments/s002_data_gap_matrix.yaml"


def _artifacts() -> tuple[dict, dict, dict]:
    """Load the immutable WS04 summary, WS05 plan, and S001 inventory."""
    return (
        load_mapping(SUMMARY_PATH),
        load_mapping(MATRIX_PATH),
        load_mapping(INVENTORY_PATH),
    )


def test_summary_regenerates_byte_for_byte_and_plan_hashes_bind_inputs():
    """Prevent a stale plan from surviving a changed protocol, audit, or decision."""
    generated = generate_summary(PROTOCOL_PATH, SCHEMA_PATH, AUDIT_PATH)
    generated_text = yaml.safe_dump(generated, sort_keys=False, allow_unicode=False)
    assert generated_text == SUMMARY_PATH.read_text(encoding="utf-8")
    _summary, plan, _inventory = _artifacts()
    assert plan["inputs"] == {
        "protocol_canonical_sha256": (
            "cd50f54f1b7d907e66ccf333783039a735f355771d7db6a62333c0067d057986"
        ),
        "protocol_file_sha256": sha256_file(PROTOCOL_PATH),
        "annotated_windows_file_sha256": sha256_file(AUDIT_PATH),
        "qualification_summary_file_sha256": sha256_file(SUMMARY_PATH),
    }


def test_every_observed_failure_has_a_valid_ranked_acquisition():
    """Require the plan to close every actual gate without inventing absent failures."""
    summary, plan, _inventory = _artifacts()
    observed = {
        code
        for item in summary["decisions"]
        for code in item["decision"]["failure_codes"]
    }
    assert set(plan["observed_failure_codes"]) == observed
    assert set(plan["gate_to_acquisitions"]) == observed
    acquisitions = {item["acquisition_id"]: item for item in plan["acquisitions"]}
    assert [item["priority"] for item in plan["acquisitions"]] == list(
        range(1, len(acquisitions) + 1)
    )
    for code, acquisition_ids in plan["gate_to_acquisitions"].items():
        assert acquisition_ids
        assert all(acquisition_id in acquisitions for acquisition_id in acquisition_ids)
        assert all(
            code in acquisitions[acquisition_id]["failed_gates_closed"]
            for acquisition_id in acquisition_ids
        )


def test_each_acquisition_is_executable_but_does_not_authorize_hardware():
    """Require concrete signals, identities, repetitions, stops, safety, and outputs."""
    _summary, plan, _inventory = _artifacts()
    assert plan["planning_only"] is True
    assert plan["hardware_execution_authorized"] is False
    required = {
        "acquisition_id",
        "priority",
        "title",
        "acquisition_type",
        "depends_on",
        "failed_gates_closed",
        "measured_signals",
        "identities",
        "operating_envelope",
        "independent_group_count",
        "repetitions",
        "randomized_order",
        "acceptance_and_stopping_rules",
        "abort_and_safety_prerequisites",
        "estimated_duration_minutes",
        "output_bundle_path",
        "manifest_path",
    }
    ids = {item["acquisition_id"] for item in plan["acquisitions"]}
    for acquisition in plan["acquisitions"]:
        assert set(acquisition) == required
        assert acquisition["measured_signals"]
        assert acquisition["identities"]
        assert acquisition["acceptance_and_stopping_rules"]
        assert acquisition["abort_and_safety_prerequisites"]
        assert acquisition["estimated_duration_minutes"] > 0
        assert set(acquisition["depends_on"]).issubset(ids)


def test_future_roles_are_exact_indivisible_and_existing_data_is_never_holdout():
    """Freeze complete future groups before outcomes and exclude all inspected data."""
    summary, plan, inventory = _artifacts()
    allocation = plan["future_group_allocation"]
    groups = allocation["groups"]
    group_ids = [item["group_id"] for item in groups]
    assert (
        len(group_ids) == len(set(group_ids)) == allocation["performance_group_count"]
    )
    actual_roles = collections.Counter(item["role"] for item in groups)
    assert dict(actual_roles) == allocation["role_counts"]
    assert {
        role: count / len(groups) for role, count in actual_roles.items()
    } == allocation["role_fractions"]
    existing_ids = {source["related_group_id"] for source in inventory["sources"]}
    assert not existing_ids.intersection(group_ids)
    assert all(item["role"] != "holdout" for item in summary["group_assignments"])
    assert all(
        item["campaign"] in {"S002-A11", "S002-A21"}
        for item in groups
        if item["role"] == "holdout"
    )
    assert allocation["holdout_access"]["forbidden_before_release"]
    assert allocation["holdout_access"]["release_condition"]
    assert allocation["holdout_access"]["contamination_action"]


def test_group_allocations_match_campaign_counts_and_dependency_order():
    """Ensure the promised independent repetitions exist in the preallocated ledger."""
    _summary, plan, _inventory = _artifacts()
    allocated = collections.Counter(
        item["campaign"] for item in plan["future_group_allocation"]["groups"]
    )
    acquisitions = {item["acquisition_id"]: item for item in plan["acquisitions"]}
    for acquisition_id in ("S002-A10", "S002-A11", "S002-A20", "S002-A21"):
        assert (
            allocated[acquisition_id]
            == acquisitions[acquisition_id]["independent_group_count"]
        )
    assert acquisitions["S002-A00"]["independent_group_count"] == 0
    assert acquisitions["S002-A11"]["depends_on"] == ["S002-A10"]
    assert acquisitions["S002-A21"]["depends_on"] == ["S002-A20"]


def test_disposition_and_s003_scope_cannot_broaden_failed_evidence():
    """Keep physical PINN claims blocked while allowing only clearly exploratory work."""
    summary, plan, _inventory = _artifacts()
    assert summary["ws04_result"] == "no-qualified-or-reduced-tuples"
    assert summary["restricted_passing_tuples"] == []
    assert plan["s002_disposition"] == "DataInsufficient"
    assert plan["s003_entry_scope"]["status"] == "blocked"
    assert (
        "physical residual-model training claim"
        in plan["s003_entry_scope"]["prohibited_now"]
    )
