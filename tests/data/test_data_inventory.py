"""Protect the deterministic legacy-data inventory and custody boundary."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
import yaml
from pidpendulum.data_inventory import (
    build_inventory,
    inspect_hardware_signature,
    materialize_retained_sources,
    sha256_file,
    write_inventory,
)


def _write_jsonl(path: Path, records: list[dict]) -> None:
    """Write compact fixture records without hiding byte-level hash differences."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(record) + "\n" for record in records))


def _complete_records() -> list[dict]:
    """Return the smallest metadata/telemetry pair satisfying the declared policy."""
    return [
        {"type": "metadata", "recipe_id": "fixture", "log_schema_version": 1},
        {
            "type": "telemetry",
            "backend": "blue",
            "tick": 0,
            "arm_count": 1,
            "pendulum_adc": 2,
            "applied_duty": 0.0,
        },
    ]


def test_hardware_signature_requires_every_declared_signal_group(tmp_path):
    """Prevent sensor-only or command-free logs from becoming control evidence."""
    complete = tmp_path / "complete.jsonl"
    incomplete = tmp_path / "incomplete.jsonl"
    _write_jsonl(complete, _complete_records())
    records = _complete_records()
    records[1].pop("applied_duty")
    _write_jsonl(incomplete, records)

    assert inspect_hardware_signature(complete).matches
    result = inspect_hardware_signature(incomplete)
    assert not result.matches
    assert not result.telemetry_action


def test_hardware_signature_rejects_simulator_impostor(tmp_path):
    """Reject simulator logs even when they mimic every hardware telemetry field."""
    impostor = tmp_path / "simulated.jsonl"
    records = _complete_records()
    records[1]["backend"] = "sim"
    _write_jsonl(impostor, records)

    result = inspect_hardware_signature(impostor)
    assert not result.matches
    assert not result.physical_backend


def test_hardware_signature_rejects_late_mixed_simulator_identity(tmp_path):
    """Scan the declared window after early hardware fields for mixed provenance."""
    mixed = tmp_path / "mixed.jsonl"
    records = _complete_records()
    records.extend({"type": "status", "tick": tick} for tick in range(3))
    records.append({"type": "status", "backend": "sim", "tick": 4})
    _write_jsonl(mixed, records)

    result = inspect_hardware_signature(mixed)
    assert result.physical_backend
    assert result.simulated_backend
    assert not result.matches


def test_inventory_enumerates_all_files_and_deduplicates_sources(tmp_path):
    """Keep every path auditable while retaining duplicate bytes only once."""
    results = tmp_path / "results"
    primary = results / "run-a" / "raw.jsonl"
    duplicate = results / "run-b" / "raw.jsonl"
    _write_jsonl(primary, _complete_records())
    duplicate.parent.mkdir(parents=True)
    duplicate.write_bytes(primary.read_bytes())
    (results / "report.md").write_text("derived\n")

    inventory = build_inventory(results)

    assert inventory["summary"]["file_count"] == 3
    assert inventory["summary"]["retained_source_count"] == 1
    files = {record["path"]: record for record in inventory["files"]}
    assert files["run-a/raw.jsonl"]["retained"]
    assert files["run-b/raw.jsonl"]["exclusion_category"] == "duplicate"
    assert files["run-b/raw.jsonl"]["duplicate_of"] == "run-a/raw.jsonl"
    assert files["report.md"]["exclusion_category"] == "derived"


def test_inventory_is_deterministic_and_contains_no_absolute_paths(tmp_path):
    """Ensure repeated generation is stable and safe for repository publication."""
    results = tmp_path / "results"
    _write_jsonl(results / "run" / "raw.jsonl", _complete_records())

    first = build_inventory(results)
    second = build_inventory(results)
    assert first == second
    encoded = yaml.safe_dump(first)
    assert str(tmp_path) not in encoded
    assert first["sources"][0]["inspection_state"] == "inspected"
    assert first["sources"][0]["split_role"] == "unassigned"
    assert first["sources"][0]["access_state"] == "local-only"


def test_malformed_jsonl_is_incomplete_not_retained(tmp_path):
    """Do not guess around corrupt records when selecting irreplaceable evidence."""
    results = tmp_path / "results"
    path = results / "broken.jsonl"
    path.parent.mkdir(parents=True)
    path.write_text('{"backend":"blue"}\nnot-json\n')

    inventory = build_inventory(results)
    record = inventory["files"][0]
    assert not record["retained"]
    assert record["exclusion_category"] == "incomplete"
    assert record["hardware_signature"]["malformed"]


def test_writer_round_trips_inventory_without_source_mutation(tmp_path):
    """Writing a manifest must not alter the raw evidence it describes."""
    results = tmp_path / "results"
    source = results / "run.jsonl"
    _write_jsonl(source, _complete_records())
    before = source.read_bytes()
    output = tmp_path / "config" / "inventory.yaml"

    inventory = build_inventory(results)
    write_inventory(inventory, output)

    assert source.read_bytes() == before
    assert yaml.safe_load(output.read_text()) == inventory


def test_materialization_copies_exact_bytes_and_refuses_existing_destination(tmp_path):
    """Protect raw immutability and prevent merging distinct archive candidates."""
    results = tmp_path / "results"
    source = results / "run" / "raw.jsonl"
    _write_jsonl(source, _complete_records())
    inventory = build_inventory(results)
    destination = tmp_path / "archive"

    index = materialize_retained_sources(inventory, results, destination)

    copied = destination / "run" / "raw.jsonl"
    assert copied.read_bytes() == source.read_bytes()
    assert sha256_file(copied) == inventory["sources"][0]["sha256"]
    assert index["source_count"] == 1
    with pytest.raises(FileExistsError):
        materialize_retained_sources(inventory, results, destination)


def test_archive_index_requires_matching_retained_boundary(tmp_path):
    """Never mark sources archived using a retrieval test for different content."""
    results = tmp_path / "results"
    _write_jsonl(results / "run.jsonl", _complete_records())
    base = build_inventory(results)
    archive = {
        "schema_version": 1,
        "retained_sources_sha256": base["retained_sources_sha256"],
        "dvc_pointer": "data/raw/fixture.dvc",
        "dvc_directory_hash": "1" * 32 + ".dir",
        "retrieval_tested_at": "2026-12-27",
        "retrieval_verification": "clean-workspace-pull-and-source-sha256",
        "verified_source_count": 1,
    }
    archived = build_inventory(results, archive)
    assert archived["sources"][0]["access_state"] == "archived"
    assert (
        archived["sources"][0]["archive"]["verified_sha256"]
        == archived["sources"][0]["sha256"]
    )

    archive["retained_sources_sha256"] = "0" * 64
    with pytest.raises(ValueError, match="does not match"):
        build_inventory(results, archive)


def test_archive_index_rejects_unverified_retrieval_claim(tmp_path):
    """A plausible pointer alone must not upgrade local files to archived evidence."""
    results = tmp_path / "results"
    _write_jsonl(results / "run.jsonl", _complete_records())
    base = build_inventory(results)
    archive = {
        "schema_version": 1,
        "retained_sources_sha256": base["retained_sources_sha256"],
        "dvc_pointer": "data/raw/unreachable.dvc",
        "dvc_directory_hash": "0" * 32 + ".dir",
        "retrieval_tested_at": "2026-12-27",
        "verified_source_count": 1,
    }

    with pytest.raises(ValueError, match="clean retrieval verification"):
        build_inventory(results, archive)
