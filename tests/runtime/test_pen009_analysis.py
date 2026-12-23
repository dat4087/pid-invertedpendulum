"""Validation and discontinuity tests for PEN-009 gap-capture analysis."""

import json

import pytest
from pidpendulum.pen009_analysis import (
    analyze_pen009_capture,
    load_pen009_capture,
)


def _record(sequence, adc):
    """Build one canonical 5 ms native gap-capture record."""
    timestamp_ns = sequence * 5_000_000
    return {
        "type": "pen009_sample",
        "sequence": sequence,
        "scheduled_ns": timestamp_ns - 100_000,
        "acquired_ns": timestamp_ns,
        "arm_count": 10,
        "pendulum_adc": adc,
        "battery_v": 0.0,
    }


def test_pen009_analysis_groups_large_jumps_without_claiming_full_gap_time(tmp_path):
    """Report observable corruption bursts while retaining ambiguity warning."""
    records = [
        _record(1, 20),
        _record(2, 10),
        _record(3, 1800),
        _record(4, 3200),
        _record(5, 4090),
        _record(6, 4080),
    ]
    path = tmp_path / "capture.jsonl"
    path.write_text("".join(json.dumps(record) + "\n" for record in records))
    loaded = load_pen009_capture(path)
    summary = analyze_pen009_capture(loaded)
    assert summary["sample_count"] == 6
    assert summary["large_jump_count"] == 2
    assert summary["discontinuity_burst_count"] == 1
    assert "lower bounds" in summary["interpretation"]


def test_pen009_loader_rejects_noncontiguous_sequence(tmp_path):
    """Do not derive timing claims from a trace with missing records."""
    path = tmp_path / "capture.jsonl"
    path.write_text(json.dumps(_record(2, 100)) + "\n")
    with pytest.raises(ValueError, match="contiguous"):
        load_pen009_capture(path)
