"""Validation tests for measured powered-hybrid animation input."""

import json

import pytest
from pidpendulum.powered_hybrid_animation import load_powered_trajectory


def _write_log(path, telemetry, dropped=0):
    """Write the minimum complete native-log envelope used by the loader."""
    records = [
        {
            "type": "metadata",
            "recipe_id": "powered-hybrid-effective-v2",
        },
        *telemetry,
        {"type": "summary", "dropped_records": dropped},
    ]
    path.write_text(
        "".join(json.dumps(record) + "\n" for record in records), encoding="utf-8"
    )


def test_loader_trims_countdown_and_retains_complete_powered_trajectory(tmp_path):
    """Start at first nonzero applied duty without discarding later standby."""
    path = tmp_path / "powered.jsonl"
    telemetry = [
        {"type": "telemetry", "release_time_ns": 5, "applied_duty": 0.0},
        {"type": "telemetry", "release_time_ns": 10, "applied_duty": 0.1},
        {"type": "telemetry", "release_time_ns": 15, "applied_duty": 0.0},
    ]
    _write_log(path, telemetry)
    assert load_powered_trajectory(path) == tuple(telemetry[1:])


def test_loader_rejects_dropped_or_never_energized_logs(tmp_path):
    """Do not present incomplete or disarmed evidence as a powered animation."""
    path = tmp_path / "powered.jsonl"
    telemetry = [
        {"type": "telemetry", "release_time_ns": 5, "applied_duty": 0.0},
        {"type": "telemetry", "release_time_ns": 10, "applied_duty": 0.0},
    ]
    _write_log(path, telemetry)
    with pytest.raises(ValueError, match="never energized"):
        load_powered_trajectory(path)
    _write_log(path, telemetry, dropped=1)
    with pytest.raises(ValueError, match="incomplete"):
        load_powered_trajectory(path)
