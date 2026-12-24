"""Tests for deterministic powered-hybrid lifecycle helpers."""

import json

import pytest
from pidpendulum.powered_hybrid_runner import summarize_log


def test_summarize_log_reports_bounded_armed_measurements(tmp_path):
    """Summarize only armed sensor releases from one complete native log."""
    path = tmp_path / "powered.jsonl"
    records = [
        {
            "type": "metadata",
            "recipe_id": "first-powered-hybrid-20pct-v1",
        },
        {
            "type": "telemetry",
            "runtime_state": 2,
            "raw_sequence": 1,
            "faults": 0,
            "applied_duty": -0.2,
            "arm_velocity_rad_s": 1.5,
            "pendulum_velocity_rad_s": -4.0,
            "battery_v": 7.8,
        },
        {"type": "summary", "dropped_records": 0},
    ]
    path.write_text("".join(json.dumps(record) + "\n" for record in records))
    assert summarize_log(path) == {
        "armed_samples": 1,
        "faults": 0,
        "peak_duty": 0.2,
        "peak_arm_rate_rad_s": 1.5,
        "peak_pendulum_rate_rad_s": 4.0,
        "minimum_battery_v": 7.8,
        "maximum_battery_v": 7.8,
    }


def test_summarize_log_rejects_dropped_records(tmp_path):
    """Never present an incomplete native trace as qualification evidence."""
    path = tmp_path / "dropped.jsonl"
    path.write_text(
        json.dumps({"type": "metadata", "recipe_id": "first-powered-hybrid-20pct-v1"})
        + "\n"
        + json.dumps({"type": "summary", "dropped_records": 1})
        + "\n"
    )
    with pytest.raises(RuntimeError, match="incomplete or dropped"):
        summarize_log(path)
