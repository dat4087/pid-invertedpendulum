"""Protect S002 source integrity, reader behavior, and audit reproducibility."""

from __future__ import annotations

import copy
import hashlib
import json
from pathlib import Path

import pytest
import yaml
from pidpendulum.dataset_qualification.annotate import decode_window_block
from pidpendulum.dataset_qualification.audit import AuditError, audit_source

ROOT = Path(__file__).parents[2]


def _write_source(root: Path, lines: list[dict] | list[str]) -> tuple[dict, Path]:
    """Create a minimal anonymous source and matching inventory entry for tests."""
    root.mkdir()
    path = root / "attached-test.jsonl"
    encoded = "".join(
        item if isinstance(item, str) else json.dumps(item) + "\n" for item in lines
    )
    path.write_text(encoded, encoding="utf-8")
    source = {
        "source_id": "anonymous-source",
        "sha256": hashlib.sha256(encoded.encode()).hexdigest(),
        "logical_path": path.name,
        "related_group_id": "attached-test",
        "reader_id": "blue-jsonl-hardware-signature-v1",
        "calibration_ids": [],
    }
    return source, path


def _lines() -> list[dict]:
    """Return one metadata record and enough valid telemetry for both horizons."""
    rows = [{"type": "metadata", "timebase": "CLOCK_MONOTONIC"}]
    rows.extend(
        {
            "type": "telemetry",
            "tick": index + 1,
            "release_time_ns": index * 5_000_000,
            "sample_time_ns": index * 5_000_000 + 100_000,
            "faults": 0,
            "raw_validity": 7,
            "state_validity": 16,
            "arm_count": index,
            "pendulum_adc": 2000,
            "battery_v": 8.0,
            "pendulum_position_rad": 3.141592653589793,
            "applied_duty": 0.1,
            "applied_bridge": 3,
        }
        for index in range(30)
    )
    return rows


def test_changed_or_missing_source_bytes_are_rejected(tmp_path):
    """Never derive metadata after immutable physical identity has changed."""
    source, path = _write_source(tmp_path / "raw", _lines())
    path.write_text("changed\n", encoding="utf-8")
    with pytest.raises(AuditError, match="source hash differs"):
        audit_source(source, path.parent)
    path.unlink()
    with pytest.raises(AuditError, match="source hash differs"):
        audit_source(source, path.parent)


def test_malformed_json_and_unsupported_reader_are_rejected(tmp_path):
    """A damaged line or unknown decoder cannot silently become evidence."""
    source, path = _write_source(tmp_path / "malformed", ["{bad json}\n"])
    with pytest.raises(AuditError, match="malformed JSON"):
        audit_source(source, path.parent)
    source, path = _write_source(tmp_path / "reader", _lines())
    source["reader_id"] = "unknown-reader"
    with pytest.raises(AuditError, match="unsupported reader"):
        audit_source(source, path.parent)


def test_source_audit_is_deterministic_and_does_not_mutate_raw_bytes(tmp_path):
    """Repeated audit produces identical YAML while preserving exact source bytes."""
    source, path = _write_source(tmp_path / "stable", _lines())
    before = path.read_bytes()
    first = audit_source(copy.deepcopy(source), path.parent)
    second = audit_source(copy.deepcopy(source), path.parent)
    assert yaml.safe_dump(first, sort_keys=False) == yaml.safe_dump(
        second, sort_keys=False
    )
    assert path.read_bytes() == before
    assert first["telemetry_record_indexing"] == (
        "zero-based-excluding-metadata-records"
    )
    assert first["calibration_scope"] == "uncalibrated-raw-coordinate-only"
    assert first["field_presence_counts"]["arm_count"] == 30
    raw_missingness = first["missingness"]["uncalibrated-raw-coordinate-only"]
    assert raw_missingness["scheduled_required_sample_slots"] == 30 * 6
    assert raw_missingness["missing_or_invalid_required_sample_slots"] == 0
    assert first["signal_provenance"]["physical_parameters"] == (
        "unavailable-no-source-binding"
    )


def test_missingness_counts_unrecorded_scheduled_samples_once(tmp_path):
    """Include tick/release gaps in slot denominators without double counting them."""
    lines = _lines()
    lines[6]["tick"] += 2
    source, path = _write_source(tmp_path / "gapped", lines)
    audited = audit_source(source, path.parent)
    raw = audited["missingness"]["uncalibrated-raw-coordinate-only"]
    assert raw["unrecorded_scheduled_sample_count"] == 2
    assert raw["scheduled_required_sample_slots"] == 32 * 6
    assert raw["missing_or_invalid_required_sample_slots"] == 2 * 6


def test_complete_artifact_covers_frozen_boundary_and_decodes_every_window():
    """Require one disposition per frozen source/group and intact compact lineage."""
    artifact = yaml.safe_load(
        (ROOT / "config/datasets/s002_annotated_windows.yaml").read_text()
    )
    inventory = yaml.safe_load(
        (ROOT / "config/datasets/source_inventory.yaml").read_text()
    )
    expected = {source["source_id"]: source for source in inventory["sources"]}
    observed = {source["source_id"]: source for source in artifact["sources"]}
    assert len(observed) == artifact["source_count"] == len(expected) == 401
    assert len({source["related_group_id"] for source in observed.values()}) == 23
    assert (
        artifact["related_group_count"] == len(artifact["related_group_timing"]) == 23
    )
    assert len(artifact["related_group_missingness"]) == 23
    assert {
        item["related_group_id"] for item in artifact["related_group_missingness"]
    } == {source["related_group_id"] for source in observed.values()}
    assert artifact["qualification_decisions_present"] is False
    assert artifact["raw_bytes_modified"] is False
    assert set(observed) == set(expected)

    for source_id, audit in observed.items():
        assert audit["source_sha256"] == expected[source_id]["sha256"]
        assert audit["related_group_id"] == expected[source_id]["related_group_id"]
        assert audit["physical_parameter_binding"]["status"] == "unavailable"
        for block in audit["window_series"].values():
            decoded = list(decode_window_block(block))
            assert len(decoded) == block["window_count"]
            assert all(len(item["annotation_key"]) == 9 for item in decoded)
