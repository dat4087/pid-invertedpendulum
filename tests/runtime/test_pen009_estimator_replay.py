"""Tests for replaying current estimator logic over raw gap captures."""

from pidpendulum.pen009_estimator_replay import replay_pen009_capture


def _record(sequence, adc):
    """Build one stable 200 Hz raw PEN-009 record."""
    timestamp_ns = sequence * 5_000_000
    return {
        "type": "pen009_sample",
        "sequence": sequence,
        "scheduled_ns": timestamp_ns - 100_000,
        "acquired_ns": timestamp_ns,
        "arm_count": 0,
        "pendulum_adc": adc,
        "battery_v": 0.0,
    }


def test_stable_capture_remains_valid_without_reacquisition():
    """Do not invent rejection or branch events in a stationary trace."""
    report = replay_pen009_capture([_record(index, 3933) for index in range(1, 31)])
    assert report["sample_count"] == 30
    assert report["invalid_sample_count"] == 0
    assert report["completed_reacquisition_count"] == 0
    assert report["branch_continuity_fault_count"] == 0
    assert report["recovered_velocity_limit_exceedance_count"] == 0


def test_sustained_outlier_run_is_reported_and_recovers():
    """Enumerate one bounded invalid interval and its six-sample recovery."""
    records = [_record(1, 3933)]
    records.extend(_record(index, 2000) for index in range(2, 22))
    records.extend(_record(index, 3933) for index in range(22, 28))
    report = replay_pen009_capture(records)
    assert report["invalid_sample_count"] == 6
    assert report["invalid_interval_count"] == 1
    assert report["completed_reacquisition_count"] == 1
    assert report["invalid_intervals"][0]["completed_reacquisition"]
    assert not report["invalid_intervals"][0]["branch_continuity_fault"]
    assert report["recovered_velocity_limit_exceedance_count"] == 0
