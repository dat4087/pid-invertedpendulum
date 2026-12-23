"""Regression tests for reduction of native pulse logs into measured reports."""

import json

from pidpendulum.motor_characterization_report import render_markdown, summarize_log


def test_completed_pulse_reports_drive_and_coast_motion(tmp_path):
    """The reducer must distinguish powered displacement from final motion."""
    path = tmp_path / "pulse.jsonl"
    records = [
        {
            "type": "telemetry",
            "runtime_state": 1,
            "faults": 0,
            "arm_count": 10,
            "requested_duty": 0,
            "arm_velocity_rad_s": 0,
            "battery_v": 8.2,
            "elapsed_drive_s": 0,
            "recipe_complete": 0,
            "recipe_aborted": 0,
        },
        {
            "type": "telemetry",
            "runtime_state": 2,
            "faults": 0,
            "arm_count": 10,
            "requested_duty": 0.2,
            "arm_velocity_rad_s": 1.0,
            "battery_v": 8.1,
            "elapsed_drive_s": 0.005,
            "recipe_complete": 0,
            "recipe_aborted": 0,
        },
        {
            "type": "telemetry",
            "runtime_state": 2,
            "faults": 0,
            "arm_count": 30,
            "requested_duty": 0.2,
            "arm_velocity_rad_s": 1.5,
            "battery_v": 8.0,
            "elapsed_drive_s": 0.25,
            "recipe_complete": 0,
            "recipe_aborted": 0,
        },
        {
            "type": "telemetry",
            "runtime_state": 1,
            "faults": 0,
            "arm_count": 40,
            "requested_duty": 0,
            "arm_velocity_rad_s": 0,
            "battery_v": 8.2,
            "elapsed_drive_s": 0.25,
            "recipe_complete": 1,
            "recipe_aborted": 0,
        },
        {"type": "summary", "dropped_records": 0},
    ]
    path.write_text("\n".join(json.dumps(record) for record in records) + "\n")

    summary = summarize_log("+20%", path)
    assert summary.final_delta_count == 30
    assert summary.drive_end_count - summary.start_count == 20
    assert summary.minimum_battery_v == 8.0
    assert "+10.0 deg" in render_markdown([summary])
