"""Shared version-1 experiment bundle contract for simulation and hardware.

Every backend writes ``records.jsonl`` using the same telemetry envelope and a
``manifest.json`` that hashes the exact record bytes and expanded configuration.
Backend-specific fields may extend telemetry records, but the versioned wire
contracts remain the replay authority.
"""

import hashlib
import json
import platform
import shutil
import subprocess

from pidpendulum.contracts import Action, EstimatedState, RawSample

BUNDLE_SCHEMA_VERSION = 1
RECORD_SCHEMA_VERSION = 1


def canonical_bytes(value):
    """Encode stable compact JSON for hashes and canonical JSONL records."""
    return json.dumps(value, sort_keys=True, separators=(",", ":")).encode()


def git_commit():
    """Return repository provenance without making logging depend on Git."""
    result = subprocess.run(
        ["git", "rev-parse", "HEAD"],
        check=False,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
    )
    return result.stdout.strip() if result.returncode == 0 else "unknown"


def configuration_hash(configuration):
    """Hash the fully expanded configuration using canonical JSON bytes."""
    return hashlib.sha256(canonical_bytes(configuration)).hexdigest()


def records_hash(path):
    """Hash exact stored record bytes so later alteration is detectable."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(65536), b""):
            digest.update(block)
    return digest.hexdigest()


def validate_telemetry_record(record, expected_backend=None):
    """Validate and decode the common replay envelope of one telemetry record."""
    if record.get("type") != "telemetry":
        raise ValueError("record is not telemetry")
    if record.get("record_schema_version") != RECORD_SCHEMA_VERSION:
        raise ValueError("unsupported record schema version")
    if expected_backend is not None and record.get("backend") != expected_backend:
        raise ValueError("unexpected record backend")
    if not isinstance(record.get("tick"), int) or not isinstance(
        record.get("release_time_ns"), int
    ):
        raise TypeError("telemetry identity or time is invalid")
    try:
        raw = RawSample.from_wire(bytes.fromhex(record["raw_sample_wire"]))
        state = EstimatedState.from_wire(bytes.fromhex(record["estimated_state_wire"]))
        requested = Action.from_wire(bytes.fromhex(record["requested_action_wire"]))
        applied = Action.from_wire(bytes.fromhex(record["applied_action_wire"]))
    except (KeyError, ValueError, TypeError) as error:
        raise ValueError("invalid telemetry wire contract") from error
    return raw, state, requested, applied


def write_manifest(
    output_directory,
    *,
    backend,
    configuration,
    record_count,
    timebase,
    outcome,
    contract_schema_version,
):
    """Write the common manifest after ``records.jsonl`` is finalized."""
    records_path = output_directory / "records.jsonl"
    manifest = {
        "bundle_schema_version": BUNDLE_SCHEMA_VERSION,
        "contract_schema_version": contract_schema_version,
        "backend": backend,
        "git_commit": git_commit(),
        "platform": platform.platform(),
        "timebase": timebase,
        "configuration": configuration,
        "configuration_sha256": configuration_hash(configuration),
        "records": "records.jsonl",
        "records_sha256": records_hash(records_path),
        "record_count": record_count,
        "outcome": outcome,
    }
    (output_directory / "manifest.json").write_bytes(
        json.dumps(manifest, indent=2, sort_keys=True).encode() + b"\n"
    )
    return manifest


def copy_records(source, destination):
    """Copy an immutable native log into a newly created bundle verbatim."""
    with source.open("rb") as input_stream, destination.open("xb") as output_stream:
        shutil.copyfileobj(input_stream, output_stream)
