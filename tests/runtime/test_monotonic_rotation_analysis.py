"""Tests for guided monotonic pendulum-rotation acceptance analysis."""

import math

from pidpendulum.monotonic_rotation_analysis import analyze_monotonic_rotation


def _records(reverse_step=False):
    """Build a ten-second one-turn trace with stationary endpoint holds."""
    records = []
    for sequence in range(1, 101):
        time_s = (sequence - 1) * 0.1
        if time_s <= 3.0:
            angle = 0.0
            velocity = 0.0
        elif time_s >= 7.0:
            angle = 2.0 * math.pi
            velocity = 0.0
        else:
            angle = (time_s - 3.0) / 4.0 * 2.0 * math.pi
            velocity = math.pi / 2.0
        if reverse_step and sequence == 50:
            angle -= 0.2
        records.append(
            {
                "raw": {
                    "timestamp_ns": int(time_s * 1e9),
                    "pendulum_adc_count": sequence % 4096,
                },
                "estimate": {
                    "validity": 120,
                    "pendulum_position_rad": angle,
                    "pendulum_velocity_rad_s": velocity,
                },
            }
        )
    return records


def test_one_positive_turn_passes_monotonic_acceptance():
    """Accept the requested turn with correct endpoint, angle, and rate signs."""
    report = analyze_monotonic_rotation(_records(), 1, 1)
    assert report["passed"]
    assert report["monotonic_violation_count"] == 0
    assert report["estimated_rotation_count"] == 1.0


def test_opposite_angle_step_fails_monotonic_acceptance():
    """Reject a branch trace containing a material opposite-direction step."""
    report = analyze_monotonic_rotation(_records(reverse_step=True), 1, 1)
    assert not report["passed"]
    assert report["monotonic_violation_count"] == 1


def test_missing_valid_endpoint_returns_failed_diagnostic_report():
    """Retain motion diagnostics when the final landmark hold is invalid."""
    records = _records()
    for record in records[-31:]:
        record["estimate"]["validity"] = 24
    report = analyze_monotonic_rotation(records, 1, 1)
    assert report["start_hold_valid"]
    assert not report["end_hold_valid"]
    assert report["measured_angle_change_rad"] is None
    assert not report["passed"]
