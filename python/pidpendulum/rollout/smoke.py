"""Run the S001 hardware-free contract interoperability smoke test.

The command deliberately consumes only committed metadata and simulator fixtures.
It validates custody before simulation, compares the scalar result with the frozen
reference, validates the run record before publication, and never reads raw physical
telemetry or contacts hardware.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import platform
import subprocess
import sys
import time
from datetime import UTC, datetime
from pathlib import Path, PurePosixPath
from typing import Any

import yaml

from pidpendulum.data_contract import (
    load_schema,
    load_yaml,
    validate_dataset_manifest,
    validate_manifest_inventory_binding,
    validate_run_record,
)
from pidpendulum.rollout.reference import (
    run_reference_rollout,
    validate_scenario,
    verify_fixture_document,
)

EXPECTED_CONFIG_FIELDS = {
    "schema_version",
    "experiment_id",
    "experiment_revision",
    "purpose",
    "backend",
    "plant",
    "controller",
    "safety",
    "required_capabilities",
    "dataset_manifest",
    "dataset_schema",
    "run_schema",
    "source_inventory",
    "reference_fixture",
    "scenario_id",
    "frozen_inputs",
}
EXPECTED_FROZEN_PATHS = {
    "config/datasets/existing_results.yaml",
    "config/datasets/source_inventory.yaml",
    "config/schemas/dataset_manifest.schema.json",
    "config/schemas/experiment_run.schema.json",
    "docs/contracts/ROLLOUT_BACKEND_CONTRACT.md",
    "python/pidpendulum/rollout/reference.py",
    "tests/fixtures/rollout/scalar_binary64_v1.json",
}
DETERMINISTIC_FIELDS = [
    "schema_version",
    "run_id",
    "experiment_id",
    "experiment_revision",
    "status",
    "source_identity",
    "randomness",
    "inputs",
    "outputs",
    "acceptance_results",
    "claims_supported",
    "limitations_and_nonclaims",
]
OBSERVATIONAL_FIELDS = [
    "environment.operating_system",
    "environment.architecture",
    "environment.compiler_or_runtime",
    "execution.started_at",
    "execution.ended_at",
    "execution.observed_resources",
]


class SmokeValidationError(ValueError):
    """Typed failure raised before a favorable smoke record can be emitted."""


def _sha256_bytes(value: bytes) -> str:
    """Return the lowercase SHA-256 identity of exact serialized bytes."""
    return hashlib.sha256(value).hexdigest()


def _sha256_file(path: Path) -> str:
    """Hash one required artifact without normalizing or rewriting it."""
    return _sha256_bytes(path.read_bytes())


def _repository_path(root: Path, value: Any, field: str) -> Path:
    """Resolve a strict repository-relative path and reject traversal or homes."""
    if not isinstance(value, str) or not value:
        raise SmokeValidationError(f"{field} must be a repository-relative path")
    relative = PurePosixPath(value)
    if relative.is_absolute() or ".." in relative.parts or value.startswith("~"):
        raise SmokeValidationError(f"{field} must be a repository-relative path")
    return root.joinpath(*relative.parts)


def _load_json(path: Path) -> dict[str, Any]:
    """Load a mapping-valued JSON artifact with a clear contract failure."""
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise SmokeValidationError(f"cannot load JSON artifact: {path.name}") from error
    if not isinstance(value, dict):
        raise SmokeValidationError(f"JSON artifact must be a mapping: {path.name}")
    return value


def _git_identity(root: Path) -> tuple[str | None, str | None]:
    """Report the commit and tracked dirty-diff identity without mutating Git."""
    revision = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=root, capture_output=True, check=False
    )
    commit = revision.stdout.decode().strip() if revision.returncode == 0 else None
    difference = subprocess.run(
        ["git", "diff", "--binary", "HEAD"],
        cwd=root,
        capture_output=True,
        check=False,
    )
    if difference.returncode != 0:
        return commit, None
    return commit, _sha256_bytes(difference.stdout) if difference.stdout else None


def _timestamp() -> str:
    """Return an explicit UTC observation for provenance, never for comparison."""
    return datetime.now(UTC).isoformat()


def deterministic_projection(record: dict[str, Any]) -> dict[str, Any]:
    """Return exactly the run-record fields declared deterministic by WS02/WS05."""
    declared = record["field_classes"]["deterministic"]
    if declared != DETERMINISTIC_FIELDS:
        raise SmokeValidationError("run record deterministic field declaration differs")
    return {field: record[field] for field in declared}


def execute_smoke(config_path: Path, output_dir: Path, root: Path) -> dict[str, Any]:
    """Validate, execute, compare, and atomically publish one smoke run record."""
    started_at = _timestamp()
    monotonic_start = time.monotonic()
    config = load_yaml(config_path)
    if set(config) != EXPECTED_CONFIG_FIELDS or config.get("schema_version") != 1:
        raise SmokeValidationError("smoke configuration fields or version differ")
    if (
        config["backend"] != "scalar-python"
        or config["plant"] != "frozen-reference-fixture"
        or config["controller"] != "fixture-action-sequence"
        or config["safety"] != "hardware-free"
        or config["required_capabilities"] != []
    ):
        raise SmokeValidationError("smoke implementation declaration was substituted")

    frozen_inputs = config["frozen_inputs"]
    if (
        not isinstance(frozen_inputs, dict)
        or set(frozen_inputs) != EXPECTED_FROZEN_PATHS
    ):
        raise SmokeValidationError("frozen input identity set differs")
    for relative, expected_hash in sorted(frozen_inputs.items()):
        frozen_path = _repository_path(root, relative, "frozen input")
        if not frozen_path.is_file() or _sha256_file(frozen_path) != expected_hash:
            raise SmokeValidationError(f"frozen input hash differs: {relative}")

    manifest_path = _repository_path(root, config["dataset_manifest"], "manifest")
    dataset_schema_path = _repository_path(
        root, config["dataset_schema"], "dataset schema"
    )
    run_schema_path = _repository_path(root, config["run_schema"], "run schema")
    inventory_path = _repository_path(root, config["source_inventory"], "inventory")
    fixture_path = _repository_path(root, config["reference_fixture"], "fixture")
    required_paths = (
        manifest_path,
        dataset_schema_path,
        run_schema_path,
        inventory_path,
        fixture_path,
        root / "pixi.lock",
    )
    if any(not path.is_file() for path in required_paths):
        raise SmokeValidationError("one or more declared smoke inputs are missing")

    manifest = load_yaml(manifest_path)
    inventory = load_yaml(inventory_path)
    validate_dataset_manifest(manifest, load_schema(dataset_schema_path))
    validate_manifest_inventory_binding(manifest, inventory)

    fixture = _load_json(fixture_path)
    verify_fixture_document(fixture)
    scenario_id = config["scenario_id"]
    cases = [
        case
        for case in fixture["scenarios"]
        if case["input"]["scenario_id"] == scenario_id
    ]
    if len(cases) != 1:
        raise SmokeValidationError("scenario identity does not resolve exactly once")
    scenario = cases[0]["input"]
    validate_scenario(scenario)
    actual = run_reference_rollout(scenario)
    if actual != cases[0]["expected"]:
        raise SmokeValidationError("scalar output differs from frozen reference")

    # Serialize and hash the rollout before constructing the record that names it.
    # The write happens only after every input and reference decision has passed.
    output_dir.mkdir(parents=True, exist_ok=True)
    rollout_path = output_dir / "rollout.json"
    rollout_bytes = (
        json.dumps(actual, indent=2, sort_keys=True, allow_nan=False) + "\n"
    ).encode()
    rollout_path.write_bytes(rollout_bytes)

    commit, dirty_hash = _git_identity(root)
    ended_at = _timestamp()
    record = {
        "schema_version": 1,
        "run_id": "s001-model-learning-smoke-v1",
        "experiment_id": config["experiment_id"],
        "experiment_revision": config["experiment_revision"],
        "status": "Completed",
        "source_identity": {
            "repository_commit": commit,
            "dirty_tree_diff_sha256": dirty_hash,
            "configuration_sha256": _sha256_file(config_path),
            "dataset_manifest_sha256": _sha256_file(manifest_path),
        },
        "environment": {
            "operating_system": platform.system(),
            "architecture": platform.machine(),
            "backend": "scalar-python",
            "device": "cpu",
            "numeric_precision": "binary64",
            "dependency_lock_sha256": _sha256_file(root / "pixi.lock"),
            "compiler_or_runtime": sys.version.split()[0],
            "worker_count": 1,
            "relevant_environment": {},
        },
        "randomness": {
            "root_seed": 0,
            "sub_seed_derivation": "no-randomness-used",
            "deterministic_mode": True,
        },
        "inputs": {
            "dataset_ids": [manifest["dataset_id"]],
            "configuration_paths": [config_path.relative_to(root).as_posix()],
            "scenario_ids": [scenario_id],
        },
        "execution": {
            "command": "pixi run model-learning-smoke",
            "started_at": started_at,
            "ended_at": ended_at,
            "termination_reason": "complete",
            "resource_bounds": {"worker_count": 1, "hardware_access": False},
            "observed_resources": {"elapsed_s": time.monotonic() - monotonic_start},
            "retry_of": None,
        },
        "outputs": [
            {
                "path": "build/s001-model-learning-smoke/rollout.json",
                "artifact_class": "GeneratedView",
                "sha256": _sha256_bytes(rollout_bytes),
            }
        ],
        "field_classes": {
            "deterministic": DETERMINISTIC_FIELDS,
            "observational": OBSERVATIONAL_FIELDS,
        },
        "deviations": [],
        "exclusions": ["raw physical bytes are not required or read"],
        "failures": [],
        "acceptance_results": [
            {"name": "dataset-contract-valid", "passed": True},
            {
                "name": "frozen-input-identities",
                "passed": True,
                "values": dict(sorted(frozen_inputs.items())),
            },
            {"name": "scalar-reference-exact-match", "passed": True},
            {
                "name": "terminal-classification",
                "passed": True,
                "value": actual["terminal_classification"],
            },
        ],
        "claims_supported": ["S001 contract interoperability"],
        "limitations_and_nonclaims": [
            "does not establish physical accuracy or dataset suitability",
            "does not qualify an accelerated backend or controller",
        ],
    }
    validate_run_record(record, load_schema(run_schema_path))
    deterministic_projection(record)
    record_path = output_dir / "run-record.yaml"
    record_path.write_text(yaml.safe_dump(record, sort_keys=False), encoding="utf-8")
    return record


def main(argv: list[str] | None = None) -> int:
    """Parse repository paths and execute the maintained smoke workflow."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        type=Path,
        default=Path("config/experiments/model_learning_smoke.yaml"),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("build/s001-model-learning-smoke"),
    )
    arguments = parser.parse_args(argv)
    root = Path.cwd().resolve()
    execute_smoke(arguments.config.resolve(), arguments.output.resolve(), root)
    print(f"smoke passed; run record: {arguments.output / 'run-record.yaml'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
