"""Build the deterministic S001 inventory of legacy ``results/`` files.

The inventory deliberately separates complete enumeration from selection. Every
regular file is hashed before a strict hardware-telemetry signature chooses candidate
physical records. The tool reads raw evidence but never edits it, and emits only
repository-relative paths and anonymous metadata.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import mimetypes
import re
import shutil
from collections import Counter, defaultdict
from dataclasses import dataclass
from pathlib import Path, PurePosixPath
from typing import Any

import yaml

INVENTORY_SCHEMA_VERSION = 1
SELECTION_POLICY_ID = "blue-control-telemetry-v1"
MAX_SIGNATURE_RECORDS = 256

TIME_FIELDS = frozenset({"tick", "release_time_ns", "sample_time_ns", "scheduled_ns"})
ARM_FIELDS = frozenset({"arm_count", "arm_position_rad", "arm_velocity_rad_s"})
PENDULUM_FIELDS = frozenset(
    {"pendulum_adc", "pendulum_position_rad", "pendulum_velocity_rad_s"}
)
ACTION_FIELDS = frozenset(
    {
        "applied_action_wire",
        "requested_action_wire",
        "applied_duty",
        "requested_duty",
        "applied_bridge",
        "requested_bridge",
    }
)
IDENTITY_FIELDS = frozenset(
    {"backend", "recipe_id", "runtime_state", "log_schema_version"}
)
PHYSICAL_BACKENDS = frozenset({"blue"})
DVC_DIRECTORY_HASH_PATTERN = re.compile(r"^[0-9a-f]{32}\.dir$")

EXCLUSION_CATEGORIES = frozenset(
    {
        "simulated",
        "derived",
        "plot_or_media",
        "progress",
        "duplicate",
        "incomplete",
        "unsupported_format",
        "unknown",
    }
)


@dataclass(frozen=True)
class FileFacts:
    """Immutable content facts collected for one repository-relative file."""

    path: str
    size_bytes: int
    sha256: str
    media_type: str


@dataclass(frozen=True)
class SignatureResult:
    """Explain whether a JSONL file satisfies the hardware telemetry boundary."""

    matches: bool
    parsed_records: int
    metadata_identity: bool
    telemetry_time: bool
    telemetry_arm: bool
    telemetry_pendulum: bool
    telemetry_action: bool
    telemetry_identity: bool
    physical_backend: bool
    simulated_backend: bool
    malformed: bool


def sha256_file(path: Path) -> str:
    """Return the SHA-256 digest of exact file bytes without loading them at once."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _canonical_hash(value: Any) -> str:
    """Hash a JSON-compatible value using stable compact key ordering."""
    encoded = json.dumps(value, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def _flatten_keys(record: dict[str, Any]) -> set[str]:
    """Expose top-level and one-level nested telemetry keys for legacy formats."""
    keys = set(record)
    for value in record.values():
        if isinstance(value, dict):
            keys.update(value)
    return keys


def inspect_hardware_signature(path: Path) -> SignatureResult:
    """Inspect up to 256 JSONL records for the declared Blue telemetry signature.

    A file matches only when its parsed records collectively establish runtime/recipe
    identity and one record contains timing, arm, pendulum, action, and runtime/Blue
    identity fields. Malformed JSON is retained as an explicit incomplete result, not
    treated as evidence by guessing around the damaged line.
    """
    metadata_identity = False
    physical_backend = False
    simulated_backend = False
    telemetry_flags = [False, False, False, False, False]
    parsed_records = 0
    malformed = False
    try:
        with path.open(encoding="utf-8") as stream:
            for line in stream:
                if parsed_records >= MAX_SIGNATURE_RECORDS:
                    break
                if not line.strip():
                    continue
                try:
                    record = json.loads(line)
                except (json.JSONDecodeError, UnicodeDecodeError):
                    malformed = True
                    break
                if not isinstance(record, dict):
                    malformed = True
                    break
                parsed_records += 1
                keys = _flatten_keys(record)
                metadata_identity = metadata_identity or bool(keys & IDENTITY_FIELDS)
                # A hardware-shaped simulator record is still simulated evidence.
                # Require an affirmative backend value instead of treating the mere
                # presence of the ``backend`` key as physical acquisition identity.
                physical_backend = (
                    physical_backend or record.get("backend") in PHYSICAL_BACKENDS
                )
                simulated_backend = simulated_backend or record.get("backend") == "sim"
                flags = (
                    bool(keys & TIME_FIELDS),
                    bool(keys & ARM_FIELDS),
                    bool(keys & PENDULUM_FIELDS),
                    bool(keys & ACTION_FIELDS),
                    bool(keys & IDENTITY_FIELDS),
                )
                telemetry_flags = [
                    previous or current
                    for previous, current in zip(telemetry_flags, flags, strict=True)
                ]
    except (OSError, UnicodeDecodeError):
        malformed = True

    matches = bool(
        not malformed
        and parsed_records
        and metadata_identity
        and physical_backend
        and not simulated_backend
        and all(telemetry_flags)
    )
    return SignatureResult(
        matches=matches,
        parsed_records=parsed_records,
        metadata_identity=metadata_identity,
        telemetry_time=telemetry_flags[0],
        telemetry_arm=telemetry_flags[1],
        telemetry_pendulum=telemetry_flags[2],
        telemetry_action=telemetry_flags[3],
        telemetry_identity=telemetry_flags[4],
        physical_backend=physical_backend,
        simulated_backend=simulated_backend,
        malformed=malformed,
    )


def enumerate_files(root: Path) -> list[FileFacts]:
    """Hash every regular file below ``root`` in lexical relative-path order."""
    files = []
    for path in sorted(
        (candidate for candidate in root.rglob("*") if candidate.is_file()),
        key=lambda candidate: candidate.relative_to(root).as_posix(),
    ):
        relative = path.relative_to(root).as_posix()
        media_type = mimetypes.guess_type(path.name)[0] or "application/octet-stream"
        files.append(
            FileFacts(
                path=relative,
                size_bytes=path.stat().st_size,
                sha256=sha256_file(path),
                media_type=media_type,
            )
        )
    return files


def _basic_exclusion(path: PurePosixPath) -> str:
    """Return a deterministic non-JSONL exclusion based only on path and suffix."""
    lowered = path.as_posix().lower()
    if "progress" in path.name.lower():
        return "progress"
    if path.suffix.lower() in {".png", ".gif", ".mp4", ".mov", ".html"}:
        return "plot_or_media"
    if any(token in lowered for token in ("simulated", "simulation", "robustness")):
        return "simulated"
    if path.suffix.lower() in {".json", ".csv", ".md", ".yaml", ".yml", ".txt"}:
        return "derived"
    if not path.suffix:
        return "unknown"
    return "unsupported_format"


def _source_id(digest: str) -> str:
    """Create a stable anonymous source identity from exact content."""
    return f"legacy-blue-{digest[:16]}"


def _apply_archive_index(
    inventory: dict[str, Any], archive_index: dict[str, Any]
) -> None:
    """Apply one verified directory-level DVC retrieval result to retained sources."""
    if archive_index.get("schema_version") != 1:
        raise ValueError("unsupported archive index schema version")
    if (
        archive_index.get("retained_sources_sha256")
        != inventory["retained_sources_sha256"]
    ):
        raise ValueError("archive index does not match retained source boundary")
    pointer = archive_index.get("dvc_pointer")
    directory_hash = archive_index.get("dvc_directory_hash")
    tested_at = archive_index.get("retrieval_tested_at")
    verification = archive_index.get("retrieval_verification")
    source_count = archive_index.get("verified_source_count")
    if not all(
        isinstance(value, str) and value
        for value in (pointer, directory_hash, tested_at)
    ):
        raise ValueError("archive index lacks verified DVC retrieval identity")
    if not pointer.startswith("data/raw/") or not pointer.endswith(".dvc"):
        raise ValueError("archive index has invalid repository-relative DVC pointer")
    if not DVC_DIRECTORY_HASH_PATTERN.fullmatch(directory_hash):
        raise ValueError("archive index has invalid DVC directory hash")
    if verification != "clean-workspace-pull-and-source-sha256":
        raise ValueError("archive index lacks maintained clean retrieval verification")
    if source_count != len(inventory["sources"]):
        raise ValueError("archive index verified source count does not match inventory")
    for source in inventory["sources"]:
        source["access_state"] = "archived"
        source["archive"] = {
            "identifier": f"dvc:{pointer}@{directory_hash}#{source['logical_path']}",
            "retrieval_command": f"pixi run dvc pull {pointer}",
            "retrieval_tested_at": tested_at,
            "verified_sha256": source["sha256"],
            "unavailability_reason": None,
        }
    inventory["summary"]["physical_input_disposition"] = (
        "locally-reproducible-physical-inputs"
    )


def build_inventory(
    results_root: Path, archive_index: dict[str, Any] | None = None
) -> dict[str, Any]:
    """Return a deterministic inventory without modifying ``results_root``.

    Duplicate JSONL content retains only the lexically first matching hardware
    record as a source. Every alias remains in the complete enumeration with a
    ``duplicate`` exclusion and a pointer to the canonical path.
    """
    facts = enumerate_files(results_root)
    digest_paths: dict[str, list[str]] = defaultdict(list)
    for fact in facts:
        digest_paths[fact.sha256].append(fact.path)

    file_records: list[dict[str, Any]] = []
    sources: list[dict[str, Any]] = []
    retained_paths: list[str] = []
    category_counts: Counter[str] = Counter()

    for fact in facts:
        pure_path = PurePosixPath(fact.path)
        canonical_path = digest_paths[fact.sha256][0]
        signature = None
        retained = False
        exclusion = None
        if pure_path.suffix.lower() == ".jsonl":
            signature = inspect_hardware_signature(results_root / pure_path)
            if fact.path != canonical_path:
                exclusion = "duplicate"
            elif signature.matches:
                retained = True
            else:
                exclusion = (
                    "simulated"
                    if "sim" in fact.path.lower() or signature.simulated_backend
                    else "incomplete"
                )
        else:
            exclusion = _basic_exclusion(pure_path)

        if exclusion is not None:
            if exclusion not in EXCLUSION_CATEGORIES:
                raise AssertionError(f"unknown exclusion category {exclusion}")
            category_counts[exclusion] += 1

        record: dict[str, Any] = {
            "path": fact.path,
            "size_bytes": fact.size_bytes,
            "sha256": fact.sha256,
            "media_type": fact.media_type,
            "retained": retained,
            "exclusion_category": exclusion,
        }
        if fact.path != canonical_path:
            record["duplicate_of"] = canonical_path
        if signature is not None:
            record["hardware_signature"] = {
                "policy": SELECTION_POLICY_ID,
                "matches": signature.matches,
                "parsed_records": signature.parsed_records,
                "metadata_identity": signature.metadata_identity,
                "telemetry_time": signature.telemetry_time,
                "telemetry_arm": signature.telemetry_arm,
                "telemetry_pendulum": signature.telemetry_pendulum,
                "telemetry_action": signature.telemetry_action,
                "telemetry_identity": signature.telemetry_identity,
                "physical_backend": signature.physical_backend,
                "simulated_backend": signature.simulated_backend,
                "malformed": signature.malformed,
            }
        file_records.append(record)

        if retained:
            retained_paths.append(fact.path)
            run_identity = pure_path.parent.as_posix()
            sources.append(
                {
                    "source_id": _source_id(fact.sha256),
                    "logical_path": fact.path,
                    "description": "Legacy BeagleBone Blue control telemetry",
                    "sha256": fact.sha256,
                    "size_bytes": fact.size_bytes,
                    "media_type": fact.media_type,
                    "reader_id": "blue-jsonl-hardware-signature-v1",
                    "acquisition_run_id": run_identity,
                    "related_group_id": run_identity,
                    "split_role": "unassigned",
                    "inspection_state": "inspected",
                    "access_state": "local-only",
                    "archive": {
                        "identifier": None,
                        "retrieval_command": None,
                        "retrieval_tested_at": None,
                        "verified_sha256": None,
                        "unavailability_reason": "DVC migration pending foundation review",
                    },
                    "calibration_ids": [],
                    "configuration_references": [],
                    "permitted_uses": ["inventory", "future-reviewed-classification"],
                    "prohibited_uses": ["untouched-holdout-claim"],
                    "privacy": {"contains_pii": False, "contains_credentials": False},
                    "retention": "retain-until-reviewed-migration",
                    "known_limitations": [
                        "legacy metadata may be incomplete",
                        "scientific suitability has not been evaluated",
                    ],
                }
            )

    enumeration_identity = [
        {"path": item.path, "size_bytes": item.size_bytes, "sha256": item.sha256}
        for item in facts
    ]
    retained_identity = [
        {"path": item["logical_path"], "sha256": item["sha256"]} for item in sources
    ]
    inventory = {
        "schema_version": INVENTORY_SCHEMA_VERSION,
        "inventory_id": "legacy-results-source-inventory-v1",
        "status": "candidate",
        "root": "results",
        "selection_policy": SELECTION_POLICY_ID,
        "complete_enumeration_sha256": _canonical_hash(enumeration_identity),
        "retained_sources_sha256": _canonical_hash(retained_identity),
        "summary": {
            "file_count": len(file_records),
            "total_size_bytes": sum(item.size_bytes for item in facts),
            "unique_content_count": len(digest_paths),
            "retained_source_count": len(sources),
            "exclusion_counts": dict(sorted(category_counts.items())),
            "physical_input_disposition": "local-only-pending-dvc-migration",
        },
        "files": file_records,
        "sources": sources,
    }
    if archive_index is not None:
        _apply_archive_index(inventory, archive_index)
    return inventory


def materialize_retained_sources(
    inventory: dict[str, Any], results_root: Path, destination: Path
) -> dict[str, Any]:
    """Copy retained bytes into a new immutable DVC candidate directory.

    Every source hash is verified before and after copying. The destination must not
    exist, preventing accidental merging with an older archive candidate.
    """
    if destination.exists():
        raise FileExistsError(f"archive destination already exists: {destination}")
    destination.mkdir(parents=True)
    index_sources = []
    for source in inventory["sources"]:
        relative = PurePosixPath(source["logical_path"])
        if relative.is_absolute() or ".." in relative.parts:
            raise ValueError("source path escapes results root")
        source_path = results_root.joinpath(*relative.parts)
        if sha256_file(source_path) != source["sha256"]:
            raise ValueError(f"source changed before migration: {relative}")
        output_path = destination.joinpath(*relative.parts)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        with source_path.open("rb") as input_stream, output_path.open(
            "xb"
        ) as output_stream:
            shutil.copyfileobj(input_stream, output_stream, length=1024 * 1024)
        if sha256_file(output_path) != source["sha256"]:
            raise ValueError(f"copied source hash mismatch: {relative}")
        index_sources.append(
            {
                "source_id": source["source_id"],
                "logical_path": source["logical_path"],
                "sha256": source["sha256"],
                "size_bytes": source["size_bytes"],
            }
        )
    bundle_index = {
        "schema_version": 1,
        "archive_id": "legacy-blue-control-telemetry-v1",
        "retained_sources_sha256": inventory["retained_sources_sha256"],
        "source_count": len(index_sources),
        "sources": index_sources,
    }
    (destination / "bundle-index.yaml").write_text(
        yaml.safe_dump(bundle_index, sort_keys=False), encoding="utf-8"
    )
    return bundle_index


def write_archive_index(
    inventory: dict[str, Any],
    *,
    pointer: str,
    directory_hash: str,
    tested_at: str,
    output: Path,
) -> None:
    """Record a successful clean-workspace DVC retrieval without storing local paths."""
    if not pointer or not directory_hash or not tested_at:
        raise ValueError("archive pointer, directory hash, and test date are required")
    value = {
        "schema_version": 1,
        "archive_id": "legacy-blue-control-telemetry-v1",
        "retained_sources_sha256": inventory["retained_sources_sha256"],
        "dvc_pointer": pointer,
        "dvc_directory_hash": directory_hash,
        "retrieval_tested_at": tested_at,
        "retrieval_verification": "clean-workspace-pull-and-source-sha256",
        "verified_source_count": len(inventory["sources"]),
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(yaml.safe_dump(value, sort_keys=False), encoding="utf-8")


def write_inventory(inventory: dict[str, Any], output: Path) -> None:
    """Write stable YAML, creating only the output parent and never source paths."""
    output.parent.mkdir(parents=True, exist_ok=True)
    text = yaml.safe_dump(inventory, sort_keys=False, allow_unicode=False)
    output.write_text(text, encoding="utf-8")


def main(argv: list[str] | None = None) -> int:
    """Parse paths, build the inventory, and print its two boundary hashes."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, default=Path("results"))
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("config/datasets/source_inventory.yaml"),
    )
    parser.add_argument(
        "--archive-index",
        type=Path,
        default=Path("config/datasets/source_archive.yaml"),
    )
    parser.add_argument("--materialize-destination", type=Path)
    parser.add_argument("--write-archive-index", type=Path)
    parser.add_argument("--dvc-pointer")
    parser.add_argument("--dvc-directory-hash")
    parser.add_argument("--retrieval-tested-at")
    arguments = parser.parse_args(argv)
    archive_index = (
        yaml.safe_load(arguments.archive_index.read_text())
        if arguments.archive_index.exists()
        else None
    )
    inventory = build_inventory(arguments.results, archive_index)
    write_inventory(inventory, arguments.output)
    if arguments.materialize_destination is not None:
        materialize_retained_sources(
            inventory, arguments.results, arguments.materialize_destination
        )
    if arguments.write_archive_index is not None:
        write_archive_index(
            inventory,
            pointer=arguments.dvc_pointer,
            directory_hash=arguments.dvc_directory_hash,
            tested_at=arguments.retrieval_tested_at,
            output=arguments.write_archive_index,
        )
    print(
        "inventory files={} retained={} enumeration_sha256={} retained_sha256={}".format(
            inventory["summary"]["file_count"],
            inventory["summary"]["retained_source_count"],
            inventory["complete_enumeration_sha256"],
            inventory["retained_sources_sha256"],
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
