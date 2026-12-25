"""Tests for deterministic powered-hybrid lifecycle helpers."""

import json

import pytest
from pidpendulum.powered_hybrid_runner import main, summarize_log


def test_summarize_log_reports_bounded_armed_measurements(tmp_path):
    """Summarize only armed sensor releases from one complete native log."""
    path = tmp_path / "powered.jsonl"
    records = [
        {
            "type": "metadata",
            "recipe_id": "powered-hybrid-effective-v2",
        },
        {
            "type": "telemetry",
            "runtime_state": 2,
            "raw_sequence": 1,
            "raw_validity": 3,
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
        json.dumps({"type": "metadata", "recipe_id": "powered-hybrid-effective-v2"})
        + "\n"
        + json.dumps({"type": "summary", "dropped_records": 1})
        + "\n"
    )
    with pytest.raises(RuntimeError, match="incomplete or dropped"):
        summarize_log(path)


def test_summarize_log_rejects_no_io_powered_trace(tmp_path):
    """A dry backend must never be presented as physical test evidence."""
    path = tmp_path / "dry.jsonl"
    records = [
        {"type": "metadata", "recipe_id": "powered-hybrid-effective-v2"},
        {
            "type": "telemetry",
            "runtime_state": 2,
            "raw_sequence": 1,
            "raw_validity": 0,
            "faults": 0,
            "applied_duty": 0.15,
        },
        {"type": "summary", "dropped_records": 0},
    ]
    path.write_text("".join(json.dumps(record) + "\n" for record in records))
    with pytest.raises(RuntimeError, match="physical sensor validity"):
        summarize_log(path)


@pytest.mark.parametrize("seconds", [0, 14.999, 90.001])
def test_runner_rejects_wall_guard_outside_native_envelope(tmp_path, seconds):
    """Keep a generous but finite wall guard around the native sample limit."""
    with pytest.raises(SystemExit) as error:
        main(
            [
                "--executable",
                str(tmp_path / "runtime"),
                "--runtime-config",
                str(tmp_path / "runtime.yaml"),
                "--output",
                str(tmp_path / "run.jsonl"),
                "--maximum-run-s",
                str(seconds),
            ]
        )
    assert error.value.code == 2
