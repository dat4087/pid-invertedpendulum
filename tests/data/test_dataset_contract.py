"""Verify S001 dataset/run schemas, custody rules, and inventory binding."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import jsonschema
import pytest
from pidpendulum.data_contract import (
    build_existing_results_manifest,
    load_schema,
    validate_dataset_manifest,
    validate_manifest_inventory_binding,
    validate_run_record,
)

SCHEMA_ROOT = Path(__file__).parents[2] / "config" / "schemas"
DIGEST_A = "a" * 64
DIGEST_B = "b" * 64


def _inventory() -> dict:
    """Return one complete retained-source inventory for adapter tests."""
    return {
        "schema_version": 1,
        "inventory_id": "fixture-inventory",
        "complete_enumeration_sha256": DIGEST_A,
        "retained_sources_sha256": DIGEST_B,
        "sources": [
            {
                "source_id": "source-a",
                "logical_path": "run/raw.jsonl",
                "sha256": DIGEST_A,
                "size_bytes": 123,
                "acquisition_run_id": "run",
                "related_group_id": "run",
                "split_role": "unassigned",
                "inspection_state": "inspected",
                "access_state": "local-only",
                "archive": {
                    "identifier": None,
                    "retrieval_command": None,
                    "retrieval_tested_at": None,
                    "verified_sha256": None,
                    "unavailability_reason": "fixture",
                },
                "calibration_ids": [],
                "reader_id": "fixture-reader",
            }
        ],
    }


def _run_record() -> dict:
    """Return a minimal valid simulated execution record."""
    return {
        "schema_version": 1,
        "run_id": "run-001",
        "experiment_id": "sim-smoke",
        "experiment_revision": 1,
        "status": "Completed",
        "source_identity": {
            "repository_commit": "abc",
            "dirty_tree_diff_sha256": None,
            "configuration_sha256": DIGEST_A,
            "dataset_manifest_sha256": DIGEST_B,
        },
        "environment": {
            "operating_system": "test",
            "architecture": "test",
            "backend": "scalar-python",
            "device": "cpu",
            "numeric_precision": "binary64",
            "dependency_lock_sha256": DIGEST_A,
            "compiler_or_runtime": "python",
            "worker_count": 1,
            "relevant_environment": {},
        },
        "randomness": {
            "root_seed": 1,
            "sub_seed_derivation": "direct",
            "deterministic_mode": True,
        },
        "inputs": {
            "dataset_ids": [],
            "configuration_paths": ["config/fixture.yaml"],
            "scenario_ids": ["fixture"],
        },
        "execution": {
            "command": "pixi run fixture",
            "started_at": None,
            "ended_at": None,
            "termination_reason": "complete",
            "resource_bounds": {},
            "observed_resources": {},
            "retry_of": None,
        },
        "outputs": [
            {
                "path": "build/fixture/output.json",
                "artifact_class": "GeneratedView",
                "sha256": DIGEST_A,
            }
        ],
        "field_classes": {
            "deterministic": ["source_identity", "inputs", "outputs"],
            "observational": ["execution.started_at", "execution.ended_at"],
        },
        "deviations": [],
        "exclusions": [],
        "failures": [],
        "acceptance_results": [{"name": "fixture", "passed": True}],
        "claims_supported": [],
        "limitations_and_nonclaims": ["fixture only"],
    }


def test_measured_manifest_and_simulated_run_are_valid():
    """Keep both physical and simulated evidence representable by shared contracts."""
    inventory = _inventory()
    manifest = build_existing_results_manifest(inventory, "revision")
    manifest_schema = load_schema(SCHEMA_ROOT / "dataset_manifest.schema.json")
    run_schema = load_schema(SCHEMA_ROOT / "experiment_run.schema.json")

    validate_dataset_manifest(manifest, manifest_schema)
    validate_manifest_inventory_binding(manifest, inventory)
    validate_run_record(_run_record(), run_schema)


def test_changed_source_hash_and_membership_are_rejected():
    """Prevent a manifest from silently substituting or omitting inventoried bytes."""
    inventory = _inventory()
    manifest = build_existing_results_manifest(inventory, "revision")
    changed = copy.deepcopy(manifest)
    changed["sources"][0]["sha256"] = DIGEST_B
    with pytest.raises(ValueError, match="hash differs"):
        validate_manifest_inventory_binding(changed, inventory)

    missing = copy.deepcopy(manifest)
    missing["sources"].clear()
    with pytest.raises(ValueError, match="membership differs"):
        validate_manifest_inventory_binding(missing, inventory)


def test_dataset_archive_state_must_match_source_access_states():
    """Prevent a migrated source set from retaining a contradictory local-only label."""
    inventory = _inventory()
    schema = load_schema(SCHEMA_ROOT / "dataset_manifest.schema.json")
    manifest = build_existing_results_manifest(inventory, "revision")
    manifest["storage_and_retention"]["archive_state"] = (
        "archived-clean-workspace-verified"
    )

    with pytest.raises(ValueError, match="archive state conflicts"):
        validate_dataset_manifest(manifest, schema)


def test_duplicate_groups_and_unresolved_lineage_are_rejected():
    """Protect independent grouping and make every derivation source resolvable."""
    inventory = _inventory()
    schema = load_schema(SCHEMA_ROOT / "dataset_manifest.schema.json")
    manifest = build_existing_results_manifest(inventory, "revision")
    duplicate = copy.deepcopy(manifest)
    duplicate["groups"].append(copy.deepcopy(duplicate["groups"][0]))
    with pytest.raises(ValueError, match="duplicate related group"):
        validate_dataset_manifest(duplicate, schema)

    unresolved = copy.deepcopy(manifest)
    unresolved["derivation"]["source_ids"] = ["missing"]
    with pytest.raises(ValueError, match="unknown source"):
        validate_dataset_manifest(unresolved, schema)


def test_inspected_holdout_and_personal_paths_are_rejected():
    """Prevent holdout relabeling and publication of workstation identity."""
    inventory = _inventory()
    schema = load_schema(SCHEMA_ROOT / "dataset_manifest.schema.json")
    manifest = build_existing_results_manifest(inventory, "revision")
    manifest["groups"][0]["split_role"] = "holdout"
    with pytest.raises(ValueError, match="cannot be holdout"):
        validate_dataset_manifest(manifest, schema)

    manifest = build_existing_results_manifest(inventory, "revision")
    manifest["sources"][0]["location"] = "/Users/example/raw.jsonl"
    with pytest.raises((jsonschema.ValidationError, ValueError)):
        validate_dataset_manifest(manifest, schema)


def test_unknown_units_roles_classes_and_missing_lineage_are_rejected():
    """Reject semantic ambiguity instead of allowing backend-specific inference."""
    inventory = _inventory()
    schema = load_schema(SCHEMA_ROOT / "dataset_manifest.schema.json")
    base = build_existing_results_manifest(inventory, "revision")
    mutations = []
    units = copy.deepcopy(base)
    units["coordinates"]["units"] = "unknown"
    mutations.append(units)
    role = copy.deepcopy(base)
    role["groups"][0]["split_role"] = "mystery"
    mutations.append(role)
    evidence = copy.deepcopy(base)
    evidence["evidence_class"] = "Unclassified"
    mutations.append(evidence)
    lineage = copy.deepcopy(base)
    del lineage["sources"][0]["repository_revision"]
    mutations.append(lineage)

    for mutation in mutations:
        with pytest.raises(jsonschema.ValidationError):
            validate_dataset_manifest(mutation, schema)


def test_run_field_classes_cannot_overlap_or_contain_personal_paths():
    """Keep deterministic comparisons explicit and observational paths anonymous."""
    schema = load_schema(SCHEMA_ROOT / "experiment_run.schema.json")
    record = _run_record()
    record["field_classes"]["observational"].append("outputs")
    with pytest.raises(ValueError, match="overlap"):
        validate_run_record(record, schema)

    record = _run_record()
    record["outputs"][0]["path"] = "/home/example/output.json"
    with pytest.raises(ValueError, match="personal path"):
        validate_run_record(record, schema)


def test_schema_files_are_valid_json_schema_documents():
    """Catch malformed schema revisions before they govern retained evidence."""
    for name in ("dataset_manifest.schema.json", "experiment_run.schema.json"):
        schema = json.loads((SCHEMA_ROOT / name).read_text())
        jsonschema.Draft202012Validator.check_schema(schema)
