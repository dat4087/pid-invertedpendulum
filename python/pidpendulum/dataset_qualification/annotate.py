"""Derive deterministic, compact S002 annotations from physical telemetry.

This module does not decide whether evidence is qualified. It finds candidate
raw-coordinate windows that obey the frozen no-cross rules and records why other
candidate starts are unusable. A compact arithmetic series expands losslessly to
zero-based telemetry-record indices and monotonic release-time bounds without
storing physical measurements in Git.
"""

from __future__ import annotations

import base64
import hashlib
import math
import struct
import zlib
from collections import Counter
from typing import Any, Iterator, Sequence

from pidpendulum.contracts import Validity

NOMINAL_PERIOD_NS = 5_000_000
HISTORY_RECORD_COUNT = 5
RAW_COORDINATE_VALIDITY = int(Validity.ARM_ENCODER | Validity.PENDULUM_ADC)
WINDOW_LINEAGE_STRUCT = struct.Struct(">IqqqH")


def infer_plant_scope(group_id: str, logical_path: str) -> tuple[str, str]:
    """Infer topology only where the immutable acquisition identity states it."""
    identity = f"{group_id}/{logical_path}".lower()
    if "detached" in identity:
        return "pendulum-detached", "explicit-detached-acquisition-identity"
    if "restrained" in identity or "locked" in identity:
        return "pendulum-restrained", "explicit-restrained-acquisition-identity"
    if any(
        marker in identity
        for marker in ("attached", "pendulum", "free-decay", "sensor")
    ):
        return "pendulum-attached", "explicit-pendulum-acquisition-identity"
    return "unknown", "topology-not-recorded"


def annotate_regime(record: dict[str, Any], plant_scope: str) -> str:
    """Apply frozen regime precedence at one initial boundary.

    Attached-pendulum labels use the logged estimated angle and its validity bit.
    With no calibration identity this is a coverage annotation, not a calibrated
    physical-coordinate claim or training target.
    """
    if plant_scope in {"pendulum-detached", "pendulum-restrained"}:
        return "motor-arm-characterization"
    if plant_scope != "pendulum-attached":
        return "invalid"
    if int(record.get("state_validity", 0)) & int(Validity.PENDULUM_POSITION) == 0:
        return "invalid"
    angle = record.get("pendulum_position_rad")
    if isinstance(angle, bool) or not isinstance(angle, (int, float)):
        return "invalid"
    if not math.isfinite(float(angle)):
        return "invalid"
    error = abs((float(angle) - math.pi + math.pi) % (2.0 * math.pi) - math.pi)
    if error <= math.radians(15.0):
        return "balance"
    if error <= math.radians(45.0):
        return "capture"
    return "swing-up"


def _boundary_reason(left: dict[str, Any], right: dict[str, Any]) -> str | None:
    """Return the first frozen no-cross violation between adjacent records."""
    required = ("tick", "release_time_ns", "sample_time_ns")
    if any(name not in left or name not in right for name in required):
        return "clock-or-tick-unavailable"
    if right["tick"] != left["tick"] + 1:
        return "tick-reset-or-gap"
    release_delta = right["release_time_ns"] - left["release_time_ns"]
    if release_delta <= 0:
        return "nonmonotonic-release-clock"
    if release_delta > NOMINAL_PERIOD_NS:
        return "release-gap-longer-than-one-period"
    if right["sample_time_ns"] <= left["sample_time_ns"]:
        return "nonmonotonic-sample-clock"
    return None


def _candidate_reason(
    records: list[dict[str, Any]], start: int, endpoint: int, plant_scope: str
) -> str | None:
    """Return a stable exclusion reason, or ``None`` for a raw-window candidate."""
    if plant_scope == "unknown":
        return "plant-scope-unavailable"
    block = records[start : endpoint + 1]
    for left, right in zip(block, block[1:]):
        reason = _boundary_reason(left, right)
        if reason is not None:
            return reason
    if any(int(record.get("faults", 0)) != 0 for record in block):
        return "faulted-sample"
    if any(
        int(record.get("raw_validity", 0)) & RAW_COORDINATE_VALIDITY
        != RAW_COORDINATE_VALIDITY
        for record in block
    ):
        return "raw-coordinate-invalid"
    if plant_scope == "pendulum-attached" and any(
        annotate_regime(record, plant_scope) == "invalid" for record in block
    ):
        # Retain explicit lineage as an exclusion: without a valid estimated angle,
        # neither initial regime nor a horizon crossing can be assigned mechanically.
        return "regime-estimate-invalid"
    if any(
        "applied_duty" not in record or "applied_bridge" not in record
        for record in block
    ):
        return "applied-action-unavailable"
    return None


def _duty_annotations(record: dict[str, Any]) -> tuple[str, str]:
    """Return frozen applied-duty direction and absolute-magnitude bin labels."""
    value = record.get("applied_duty")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return "unavailable", "unavailable"
    duty = float(value)
    if not math.isfinite(duty) or abs(duty) > 1.0:
        return "unavailable", "unavailable"
    direction = "zero" if duty == 0.0 else ("positive" if duty > 0.0 else "negative")
    magnitude = abs(duty)
    if magnitude == 0.0:
        duty_bin = "zero"
    elif magnitude < 0.15:
        duty_bin = "low"
    elif magnitude < 0.35:
        duty_bin = "medium"
    elif magnitude < 0.60:
        duty_bin = "high"
    else:
        duty_bin = "very-high"
    return direction, duty_bin


def _valid_battery_sample(record: dict[str, Any]) -> bool:
    """Return whether one sample contains a finite, validity-backed bus voltage."""
    value = record.get("battery_v")
    return bool(
        int(record.get("raw_validity", 0)) & int(Validity.BATTERY_VOLTAGE)
        and isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
        and float(value) >= 0.0
    )


def _annotation_key(
    block: list[dict[str, Any]], plant_scope: str
) -> tuple[str, bool, str, str, str, str, str, str, int | str]:
    """Return complete-window attributes shared by one compact series."""
    initial = block[HISTORY_RECORD_COUNT - 1]
    endpoint = block[-1]
    regime = annotate_regime(initial, plant_scope)
    battery = "measured" if all(map(_valid_battery_sample, block)) else "unavailable"
    state = "estimated" if int(initial.get("state_validity", 0)) else "unavailable"
    direction, duty_bin = _duty_annotations(initial)
    voltage = initial.get("battery_v")
    voltage_bin: int | str = "unavailable"
    if (
        _valid_battery_sample(initial)
        and isinstance(voltage, (int, float))
        and not isinstance(voltage, bool)
        and math.isfinite(float(voltage))
        and float(voltage) >= 0.0
    ):
        voltage_bin = math.floor(float(voltage) / 0.5)
    return (
        regime,
        annotate_regime(endpoint, plant_scope) != regime,
        plant_scope,
        battery,
        state,
        "unavailable",
        direction,
        duty_bin,
        voltage_bin,
    )


def derive_window_series(
    records: list[dict[str, Any]], plant_scope: str, horizon_intervals: int
) -> tuple[list[dict[str, Any]], Counter[str]]:
    """Select nonoverlapping target intervals and encode them as exact series.

    Indices are zero-based within telemetry records; metadata records do not consume
    an index. Histories may overlap, but prediction intervals do not. Advancing every
    considered candidate by the horizon implements the frozen greedy selection.
    """
    series: list[dict[str, Any]] = []
    exclusions: Counter[str] = Counter()
    initial_index = HISTORY_RECORD_COUNT - 1
    while initial_index + horizon_intervals < len(records):
        history_start = initial_index - (HISTORY_RECORD_COUNT - 1)
        endpoint_index = initial_index + horizon_intervals
        reason = _candidate_reason(records, history_start, endpoint_index, plant_scope)
        if reason is not None:
            exclusions[reason] += 1
            initial_index += horizon_intervals
            continue

        key = _annotation_key(records[history_start : endpoint_index + 1], plant_scope)
        previous = series[-1] if series else None
        expected_index = (
            previous["first_initial_record_index"]
            + previous["step_records"] * previous["window_count"]
            if previous
            else None
        )
        if (
            previous
            and previous["annotation_key"] == list(key)
            and expected_index == initial_index
            and records[history_start]["release_time_ns"]
            == previous["first_history_start_release_time_ns"]
            + previous["step_release_time_ns"] * previous["window_count"]
            and records[initial_index]["release_time_ns"]
            == previous["first_initial_release_time_ns"]
            + previous["step_release_time_ns"] * previous["window_count"]
            and records[endpoint_index]["release_time_ns"]
            == previous["first_endpoint_release_time_ns"]
            + previous["step_release_time_ns"] * previous["window_count"]
        ):
            previous["window_count"] += 1
        else:
            release_time = records[initial_index]["release_time_ns"]
            series.append(
                {
                    "first_initial_record_index": initial_index,
                    "first_history_start_release_time_ns": records[history_start][
                        "release_time_ns"
                    ],
                    "first_initial_release_time_ns": release_time,
                    "first_endpoint_release_time_ns": records[endpoint_index][
                        "release_time_ns"
                    ],
                    "step_records": horizon_intervals,
                    "step_release_time_ns": horizon_intervals * NOMINAL_PERIOD_NS,
                    "window_count": 1,
                    "history_record_count": HISTORY_RECORD_COUNT,
                    "horizon_interval_count": horizon_intervals,
                    "annotation_key": list(key),
                    "target_representation": "raw-coordinate-delta",
                    "target_outputs": ["arm_count_delta", "pendulum_adc_delta"],
                    "calibration_scope": "uncalibrated-raw-coordinate-only",
                }
            )
        initial_index += horizon_intervals
    return series, exclusions


def expand_series(series: dict[str, Any]) -> Iterator[dict[str, int]]:
    """Yield exact record and release-time lineage for one compact window series."""
    for offset in range(series["window_count"]):
        initial = series["first_initial_record_index"] + offset * series["step_records"]
        initial_time = (
            series["first_initial_release_time_ns"]
            + offset * series["step_release_time_ns"]
        )
        horizon = series["horizon_interval_count"]
        yield {
            "history_start_record_index": initial - (HISTORY_RECORD_COUNT - 1),
            "initial_record_index": initial,
            "endpoint_record_index": initial + horizon,
            "history_start_release_time_ns": series[
                "first_history_start_release_time_ns"
            ]
            + offset * series["step_release_time_ns"],
            "initial_release_time_ns": initial_time,
            "endpoint_release_time_ns": series["first_endpoint_release_time_ns"]
            + offset * series["step_release_time_ns"],
        }


def encode_window_series(series_values: Sequence[dict[str, Any]]) -> dict[str, Any]:
    """Encode exact lineage and annotation IDs as deterministic compressed bytes.

    Each big-endian record contains an unsigned telemetry initial index, signed
    history/initial/endpoint release times in nanoseconds, and an unsigned index
    into the returned annotation vocabulary. The SHA-256 covers uncompressed bytes,
    allowing consumers to detect corruption independently of zlib transport.
    """
    vocabulary: list[list[Any]] = []
    vocabulary_index: dict[tuple[Any, ...], int] = {}
    payload = bytearray()
    window_count = 0
    for series in series_values:
        key = tuple(series["annotation_key"])
        annotation_id = vocabulary_index.get(key)
        if annotation_id is None:
            annotation_id = len(vocabulary)
            if annotation_id > 65535:
                raise ValueError("annotation vocabulary exceeds encoding capacity")
            vocabulary_index[key] = annotation_id
            vocabulary.append(list(key))
        for lineage in expand_series(series):
            payload.extend(
                WINDOW_LINEAGE_STRUCT.pack(
                    lineage["initial_record_index"],
                    lineage["history_start_release_time_ns"],
                    lineage["initial_release_time_ns"],
                    lineage["endpoint_release_time_ns"],
                    annotation_id,
                )
            )
            window_count += 1
    raw = bytes(payload)
    return {
        "encoding": "zlib-base64-big-endian-IqqqH-v1",
        "record_indexing": "zero-based-telemetry-only",
        "record_size_bytes": WINDOW_LINEAGE_STRUCT.size,
        "window_count": window_count,
        "uncompressed_sha256": hashlib.sha256(raw).hexdigest(),
        "annotation_vocabulary": vocabulary,
        "payload": base64.b64encode(zlib.compress(raw, level=9)).decode("ascii"),
    }


def decode_window_block(block: dict[str, Any]) -> Iterator[dict[str, Any]]:
    """Validate and yield every exact lineage record from one encoded block."""
    if block.get("encoding") != "zlib-base64-big-endian-IqqqH-v1":
        raise ValueError("unsupported window-lineage encoding")
    raw = zlib.decompress(base64.b64decode(block["payload"], validate=True))
    if hashlib.sha256(raw).hexdigest() != block["uncompressed_sha256"]:
        raise ValueError("window-lineage checksum differs")
    if len(raw) != block["window_count"] * WINDOW_LINEAGE_STRUCT.size:
        raise ValueError("window-lineage length differs")
    vocabulary = block["annotation_vocabulary"]
    for offset in range(0, len(raw), WINDOW_LINEAGE_STRUCT.size):
        initial, history_time, initial_time, endpoint_time, annotation_id = (
            WINDOW_LINEAGE_STRUCT.unpack_from(raw, offset)
        )
        if annotation_id >= len(vocabulary):
            raise ValueError("window annotation ID is out of range")
        yield {
            "initial_record_index": initial,
            "history_start_release_time_ns": history_time,
            "initial_release_time_ns": initial_time,
            "endpoint_release_time_ns": endpoint_time,
            "annotation_key": vocabulary[annotation_id],
        }
