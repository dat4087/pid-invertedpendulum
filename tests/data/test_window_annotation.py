"""Protect deterministic S002 window boundaries, labels, and compact lineage."""

from __future__ import annotations

import copy
import math

import pytest
from pidpendulum.dataset_qualification.annotate import (
    annotate_regime,
    decode_window_block,
    derive_window_series,
    encode_window_series,
    expand_series,
    infer_plant_scope,
)


def _records(count: int = 30) -> list[dict]:
    """Build synthetic 200 Hz telemetry with every raw candidate input valid."""
    return [
        {
            "tick": index + 1,
            "release_time_ns": index * 5_000_000,
            "sample_time_ns": index * 5_000_000 + 100_000,
            "faults": 0,
            "raw_validity": 7,
            "battery_v": 8.0,
            "state_validity": 16,
            "pendulum_position_rad": math.pi,
            "applied_duty": 0.2,
            "applied_bridge": 3,
        }
        for index in range(count)
    ]


def test_scope_and_regime_precedence_are_mechanical():
    """Prevent observed motion or overlapping angle edges from changing labels."""
    assert infer_plant_scope("detached-arm-run", "records.jsonl")[0] == (
        "pendulum-detached"
    )
    assert infer_plant_scope("manual-free-decay-locked", "records.jsonl")[0] == (
        "pendulum-restrained"
    )
    assert infer_plant_scope("unlabeled", "records.jsonl")[0] == "unknown"
    record = _records(1)[0]
    assert annotate_regime(record, "pendulum-attached") == "balance"
    record["pendulum_position_rad"] = math.pi + math.radians(30)
    assert annotate_regime(record, "pendulum-attached") == "capture"
    record["pendulum_position_rad"] = 0.0
    assert annotate_regime(record, "pendulum-attached") == "swing-up"


@pytest.mark.parametrize(
    "mutation, reason",
    [
        (lambda rows: rows[5].update(tick=99), "tick-reset-or-gap"),
        (
            lambda rows: rows[5].update(release_time_ns=rows[4]["release_time_ns"]),
            "nonmonotonic-release-clock",
        ),
        (
            lambda rows: rows[5].update(release_time_ns=31_000_000),
            "release-gap-longer-than-one-period",
        ),
        (
            lambda rows: rows[5].update(sample_time_ns=rows[4]["sample_time_ns"]),
            "nonmonotonic-sample-clock",
        ),
        (lambda rows: rows[5].update(raw_validity=0), "raw-coordinate-invalid"),
        (lambda rows: rows[5].update(state_validity=0), "regime-estimate-invalid"),
        (lambda rows: rows[5].update(faults=1), "faulted-sample"),
    ],
)
def test_forbidden_boundaries_and_invalid_samples_are_excluded(mutation, reason):
    """Reject gaps, resets, bad clocks, faults, and invalid raw coordinates."""
    records = _records()
    mutation(records)
    _series, exclusions = derive_window_series(records, "pendulum-attached", 1)
    assert exclusions[reason] > 0


def test_compact_series_expands_to_exact_record_and_time_bounds():
    """Make compact Git metadata exactly reversible without storing raw values."""
    records = _records()
    series, exclusions = derive_window_series(records, "pendulum-attached", 20)
    assert not exclusions
    assert len(series) == 1
    expanded = list(expand_series(series[0]))
    assert expanded == [
        {
            "history_start_record_index": 0,
            "initial_record_index": 4,
            "endpoint_record_index": 24,
            "history_start_release_time_ns": 0,
            "initial_release_time_ns": 20_000_000,
            "endpoint_release_time_ns": 120_000_000,
        }
    ]


def test_series_never_crosses_sources_or_mutates_records():
    """Source-local calls provide the no-source/group-crossing custody boundary."""
    first = _records(15)
    second = _records(15)
    original = copy.deepcopy(first)
    first_series, _ = derive_window_series(first, "pendulum-attached", 1)
    second_series, _ = derive_window_series(second, "pendulum-attached", 1)
    assert first == original
    assert first_series and second_series
    assert max(
        item["endpoint_record_index"]
        for series in first_series
        for item in expand_series(series)
    ) < len(first)


def test_uncalibrated_candidates_never_claim_si_targets():
    """Preserve the amended raw-delta contract when calibration IDs are absent."""
    series, _ = derive_window_series(_records(), "pendulum-attached", 1)
    assert series
    assert {item["calibration_scope"] for item in series} == {
        "uncalibrated-raw-coordinate-only"
    }
    assert {tuple(item["target_outputs"]) for item in series} == {
        ("arm_count_delta", "pendulum_adc_delta")
    }


def test_voltage_provenance_covers_history_and_complete_horizon():
    """Do not infer a measured sequence from a valid initial battery sample alone."""
    records = _records()
    records[2]["raw_validity"] = 3
    series, _ = derive_window_series(records, "pendulum-attached", 1)
    assert series
    first_window = next(
        item for item in series if item["first_initial_record_index"] == 4
    )
    assert first_window["annotation_key"][3] == "unavailable"


def test_compressed_lineage_round_trip_is_exact_and_deterministic():
    """Protect the compact tracked format from loss, corruption, or unstable bytes."""
    series, _ = derive_window_series(_records(), "pendulum-attached", 1)
    first = encode_window_series(series)
    second = encode_window_series(series)
    assert first == second
    decoded = list(decode_window_block(first))
    expected = [
        {**lineage, "annotation_key": compact["annotation_key"]}
        for compact in series
        for lineage in expand_series(compact)
    ]
    # The encoded form stores all clock bounds and the initial index. History and
    # endpoint record indices remain mechanically derived from the frozen horizon.
    for item in expected:
        item.pop("history_start_record_index")
        item.pop("endpoint_record_index")
    assert decoded == expected

    damaged = copy.deepcopy(first)
    damaged["uncompressed_sha256"] = "0" * 64
    with pytest.raises(ValueError, match="checksum differs"):
        list(decode_window_block(damaged))
