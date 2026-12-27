"""Build and validate S001 dataset manifests and experiment run records.

The adapter consumes only the committed WS01 inventory. It never scans arbitrary
paths, rewrites telemetry, assigns scientific suitability, or invents missing
provenance. Unknown legacy facts remain explicit limitations.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import subprocess
from pathlib import Path
from typing import Any

import jsonschema
import yaml

PERSONAL_PATH_PATTERNS = (
    re.compile(r"(?:^|[\s:'\"])/Users/"),
    re.compile(r"(?:^|[\s:'\"])/home/"),
    re.compile(r"[A-Za-z]:\\Users\\"),
    re.compile(r"(?:^|[\s:'\"])~/"),
)


def canonical_sha256(value: Any) -> str:
    """Hash JSON-compatible metadata using stable compact key ordering."""
    encoded = json.dumps(value, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def _git_revision() -> str:
    """Return the current Git identity without requiring a clean worktree."""
    result = subprocess.run(
        ["git", "rev-parse", "HEAD"],
        check=False,
        capture_output=True,
        text=True,
    )
    return result.stdout.strip() if result.returncode == 0 else "unknown"


def _candidate_implementation_revision() -> str:
    """Identify the uncommitted WS01/WS02 implementation by reproducible content.

    The base Git revision alone cannot identify newly added sprint files.  Hash the
    implementation and governing schemas so a review can reproduce the exact
    adapter identity before the project owner authorizes a commit.
    """
    root = Path(__file__).resolve().parents[2]
    paths = [
        Path("python/pidpendulum/data_inventory.py"),
        Path("python/pidpendulum/data_contract.py"),
        Path("config/schemas/dataset_manifest.schema.json"),
        Path("config/schemas/experiment_run.schema.json"),
    ]
    digest = hashlib.sha256()
    for relative in paths:
        digest.update(relative.as_posix().encode())
        digest.update(b"\0")
        digest.update((root / relative).read_bytes())
        digest.update(b"\0")
    return f"git:{_git_revision()}+s001-content:{digest.hexdigest()}"


def load_yaml(path: Path) -> dict[str, Any]:
    """Load one mapping-valued YAML document with a typed failure."""
    value = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise TypeError(f"{path} must contain a mapping")
    return value


def load_schema(path: Path) -> dict[str, Any]:
    """Load one JSON Schema document from its authoritative repository path."""
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise TypeError(f"{path} must contain a schema mapping")
    return value


def reject_personal_paths(value: Any) -> None:
    """Reject serialized personal home paths while allowing relative artifact paths."""
    serialized = yaml.safe_dump(value, sort_keys=True)
    if any(pattern.search(serialized) for pattern in PERSONAL_PATH_PATTERNS):
        raise ValueError("manifest contains a prohibited personal path")


def validate_dataset_manifest(manifest: dict[str, Any], schema: dict[str, Any]) -> None:
    """Validate schema plus custody rules JSON Schema cannot express.

    Related groups may occur exactly once, source references must resolve, derivation
    parents must identify declared sources, and inspected/contaminated evidence can
    never be labeled as an untouched holdout.
    """
    jsonschema.Draft202012Validator(schema).validate(manifest)
    reject_personal_paths(manifest)

    source_ids = [source["source_id"] for source in manifest["sources"]]
    if len(source_ids) != len(set(source_ids)):
        raise ValueError("duplicate source identity")
    source_set = set(source_ids)

    group_ids: set[str] = set()
    grouped_sources: set[str] = set()
    for group in manifest["groups"]:
        if group["group_id"] in group_ids:
            raise ValueError("duplicate related group membership")
        group_ids.add(group["group_id"])
        for source_id in group["source_ids"]:
            if source_id not in source_set:
                raise ValueError("group references an unknown source")
            if source_id in grouped_sources:
                raise ValueError("one source appears in multiple split groups")
            grouped_sources.add(source_id)
        if (
            group["split_role"] == "holdout"
            and group["inspection_state"] != "untouched"
        ):
            raise ValueError("inspected or contaminated evidence cannot be holdout")

    for parent in manifest["derivation"]["source_ids"]:
        if parent not in source_set:
            raise ValueError("derivation references an unknown source")

    source_access_states = {source["access_state"] for source in manifest["sources"]}
    expected_archive_state = (
        "archived-clean-workspace-verified"
        if source_access_states == {"archived"}
        else "physical-inputs-not-fully-archived"
    )
    actual_archive_state = manifest["storage_and_retention"]["archive_state"]
    if actual_archive_state != expected_archive_state:
        raise ValueError("dataset archive state conflicts with source access states")


def validate_run_record(record: dict[str, Any], schema: dict[str, Any]) -> None:
    """Validate a run record and its deterministic/observational field partition."""
    jsonschema.Draft202012Validator(schema).validate(record)
    reject_personal_paths(record)
    deterministic = set(record["field_classes"]["deterministic"])
    observational = set(record["field_classes"]["observational"])
    overlap = deterministic & observational
    if overlap:
        raise ValueError(f"run field classes overlap: {sorted(overlap)}")


def validate_manifest_inventory_binding(
    manifest: dict[str, Any], inventory: dict[str, Any]
) -> None:
    """Require manifest sources and hashes to match the complete retained inventory."""
    inventory_sources = {source["source_id"]: source for source in inventory["sources"]}
    manifest_sources = {source["source_id"]: source for source in manifest["sources"]}
    if set(manifest_sources) != set(inventory_sources):
        raise ValueError("manifest source membership differs from inventory")
    for source_id, inventory_source in inventory_sources.items():
        manifest_source = manifest_sources[source_id]
        if manifest_source["sha256"] != inventory_source["sha256"]:
            raise ValueError(f"source hash differs from inventory: {source_id}")
        expected_location = f"results/{inventory_source['logical_path']}"
        if manifest_source["location"] != expected_location:
            raise ValueError(f"source location differs from inventory: {source_id}")
    inventory_block = manifest["inventory"]
    if (
        inventory_block["complete_enumeration_sha256"]
        != inventory["complete_enumeration_sha256"]
        or inventory_block["retained_sources_sha256"]
        != inventory["retained_sources_sha256"]
    ):
        raise ValueError("manifest inventory boundary hash differs from inventory")


def build_existing_results_manifest(
    inventory: dict[str, Any], repository_revision: str
) -> dict[str, Any]:
    """Adapt every retained WS01 source into a draft physical manifest.

    Split assignments remain ``unassigned`` and every legacy source remains
    ``inspected``. This preserves custody truth without assessing whether the source
    is useful, calibrated, independent, or representative.
    """
    if inventory.get("schema_version") != 1:
        raise ValueError("unsupported inventory schema version")
    sources = []
    grouped_source_ids: dict[str, list[str]] = {}
    for source in inventory["sources"]:
        sources.append(
            {
                "source_id": source["source_id"],
                "location": f"results/{source['logical_path']}",
                "sha256": source["sha256"],
                "size_bytes": source["size_bytes"],
                "acquisition_experiment": source["acquisition_run_id"],
                "repository_revision": "unknown-at-acquisition",
                "hardware_unit_id": "beaglebone-blue-pendulum-unit",
                "calibration_ids": source["calibration_ids"],
                "software_ids": [],
                "reader_id": source["reader_id"],
                "access_state": source["access_state"],
                "archive": source["archive"],
            }
        )
        grouped_source_ids.setdefault(source["related_group_id"], []).append(
            source["source_id"]
        )

    groups = [
        {
            "group_id": group_id,
            "source_ids": sorted(source_ids),
            "split_role": "unassigned",
            "inspection_state": "inspected",
            "split_reason": "legacy evidence; scientific assignment pending S002",
            "included": True,
            "exclusion_reason": None,
        }
        for group_id, source_ids in sorted(grouped_source_ids.items())
    ]

    archive_state = (
        "archived-clean-workspace-verified"
        if sources and {source["access_state"] for source in sources} == {"archived"}
        else "physical-inputs-not-fully-archived"
    )
    return {
        "schema_version": 1,
        "dataset_id": "legacy-blue-control-telemetry-v1",
        "revision": 1,
        "status": "Draft",
        "evidence_class": "PhysicalRaw",
        "title": "Inventoried legacy Blue control telemetry",
        "description": (
            "Strict hardware-signature sources retained by S001.WS01; suitability "
            "and split assignment remain intentionally unresolved"
        ),
        "owner_role": "Project data owner",
        "inventory": {
            "inventory_id": inventory["inventory_id"],
            "repository_revision": repository_revision,
            "complete_enumeration_sha256": inventory["complete_enumeration_sha256"],
            "retained_sources_sha256": inventory["retained_sources_sha256"],
        },
        "sources": sources,
        "coordinates": {
            "state_order": [
                "arm_position_rad",
                "pendulum_position_rad",
                "arm_velocity_rad_s",
                "pendulum_velocity_rad_s",
            ],
            "units": "SI-with-explicit-raw-counts",
            "angle_storage": "continuous-unwrapped-estimates",
            "sample_clock": "monotonic",
            "nominal_sample_period_s": None,
            "synchronization_uncertainty_s": None,
        },
        "record_schema": {
            "reader_id": "blue-jsonl-hardware-signature-v1",
            "required_semantic_groups": [
                "time",
                "arm",
                "pendulum",
                "action",
                "runtime_identity",
            ],
            "known_gaps": [
                "legacy calibration identity is not uniformly recorded",
                "acquisition repository revision is not uniformly recorded",
                "nominal sample interval requires per-source validation",
            ],
            "quality_flags": [],
        },
        "groups": groups,
        "derivation": {
            "source_ids": [],
            "command": None,
            "implementation_revision": None,
            "parameters": {},
        },
        "custody": {
            "frozen_at": None,
            "frozen_by_role": None,
            "independent_holdout_review": None,
            "contamination_events": [
                "all legacy sources are marked inspected and cannot be untouched holdout"
            ],
        },
        "permitted_uses": ["inventory", "future-reviewed-classification"],
        "prohibited_uses": ["untouched-holdout-claim", "unreviewed-model-claim"],
        "privacy_and_license": {
            "contains_pii": False,
            "contains_credentials": False,
            "license_or_restriction": "project-internal",
        },
        "storage_and_retention": {
            "tracked_in_git": False,
            "archive_state": archive_state,
            "retention_requirement": "retain-until-reviewed-migration",
        },
        "limitations_and_nonclaims": [
            "schema validity does not establish signal quality or suitability",
            "no source is an untouched holdout",
        ],
    }


def write_yaml(value: dict[str, Any], output: Path) -> None:
    """Write deterministic human-readable YAML to a repository artifact path."""
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(
        yaml.safe_dump(value, sort_keys=False, allow_unicode=False), encoding="utf-8"
    )


def main(argv: list[str] | None = None) -> int:
    """Build and validate the draft legacy manifest from the WS01 inventory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--inventory",
        type=Path,
        default=Path("config/datasets/source_inventory.yaml"),
    )
    parser.add_argument(
        "--schema",
        type=Path,
        default=Path("config/schemas/dataset_manifest.schema.json"),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("config/datasets/existing_results.yaml"),
    )
    arguments = parser.parse_args(argv)
    inventory = load_yaml(arguments.inventory)
    manifest = build_existing_results_manifest(
        inventory, _candidate_implementation_revision()
    )
    validate_dataset_manifest(manifest, load_schema(arguments.schema))
    validate_manifest_inventory_binding(manifest, inventory)
    write_yaml(manifest, arguments.output)
    print(
        f"manifest dataset={manifest['dataset_id']} sources={len(manifest['sources'])} "
        f"sha256={canonical_sha256(manifest)}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
