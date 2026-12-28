"""Audit immutable S001 telemetry and emit traceable S002 window metadata.

The scanner verifies every source hash before parsing it, reads each JSONL source
without changing it, and stores no physical sample values in Git. Its output is an
audit/derivation artifact for WS04, not a dataset qualification decision.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import Counter
from pathlib import Path
from typing import Any

import yaml

from pidpendulum.contracts import Validity
from pidpendulum.data_inventory import sha256_file
from pidpendulum.dataset_qualification.annotate import (
    NOMINAL_PERIOD_NS,
    derive_window_series,
    encode_window_series,
    infer_plant_scope,
)
from pidpendulum.dataset_qualification.protocol import (
    EXPECTED_PROTOCOL_CANONICAL_SHA256,
    canonical_sha256,
    load_mapping,
    validate_protocol,
)

SUPPORTED_READER = "blue-jsonl-hardware-signature-v1"
FIELD_UNITS = {
    "tick": "count",
    "release_time_ns": "ns-monotonic",
    "sample_time_ns": "ns-monotonic",
    "arm_count": "count",
    "pendulum_adc": "count",
    "battery_v": "V",
    "arm_position_rad": "rad-estimated",
    "pendulum_position_rad": "rad-estimated",
    "arm_velocity_rad_s": "rad/s-estimated",
    "pendulum_velocity_rad_s": "rad/s-estimated",
    "requested_duty": "fraction-commanded",
    "applied_duty": "fraction-applied",
    "requested_bridge": "enum-commanded",
    "applied_bridge": "enum-applied",
}
RAW_REQUIRED_SIGNALS = (
    "arm_encoder_count",
    "pendulum_adc_count",
    "battery_voltage_v",
    "raw_validity_history",
    "applied_duty_sequence",
    "applied_bridge_sequence",
)
SI_REQUIRED_SIGNALS = (
    "arm_position_rad",
    "pendulum_position_rad",
    "arm_velocity_rad_s",
    "pendulum_velocity_rad_s",
    "state_validity_history",
    "battery_voltage_v",
    "applied_duty_sequence",
    "applied_bridge_sequence",
)
PHYSICAL_PARAMETER_REFERENCE_FIELDS = (
    "plant_profile_id",
    "physical_parameter_profile",
    "parameter_profile_id",
)


class AuditError(ValueError):
    """Reject changed bytes, malformed records, or unsupported audit inputs."""


def _parse_source(
    path: Path, source_id: str
) -> tuple[list[dict], list[dict], Counter[str]]:
    """Parse one verified JSONL file and inventory supported non-sample records."""
    metadata: list[dict[str, Any]] = []
    telemetry: list[dict[str, Any]] = []
    ancillary: Counter[str] = Counter()
    try:
        with path.open(encoding="utf-8") as stream:
            for line_number, line in enumerate(stream, 1):
                try:
                    record = json.loads(line)
                except json.JSONDecodeError as error:
                    raise AuditError(
                        f"malformed JSON in {source_id}:{line_number}"
                    ) from error
                if not isinstance(record, dict):
                    raise AuditError(
                        f"non-mapping JSON record in {source_id}:{line_number}"
                    )
                if record.get("type") == "metadata":
                    metadata.append(record)
                elif record.get("type") == "telemetry":
                    telemetry.append(record)
                elif record.get("type") == "summary":
                    # Native loggers append a dropped-record summary. It is audit
                    # evidence but never consumes a telemetry-record index.
                    ancillary["summary"] += 1
                else:
                    raise AuditError(
                        f"unsupported record type in {source_id}:{line_number}"
                    )
    except UnicodeDecodeError as error:
        raise AuditError(f"non-UTF-8 source: {source_id}") from error
    return metadata, telemetry, ancillary


def _timing_audit(records: list[dict[str, Any]]) -> dict[str, Any]:
    """Summarize clock availability, gaps, resets, and acquisition lateness."""
    errors_ns: list[int] = []
    issues: Counter[str] = Counter()
    for record in records:
        if "sample_time_ns" in record and "release_time_ns" in record:
            errors_ns.append(abs(record["sample_time_ns"] - record["release_time_ns"]))
    for left, right in zip(records, records[1:]):
        required = ("tick", "release_time_ns", "sample_time_ns")
        if any(name not in left or name not in right for name in required):
            issues["clock-or-tick-unavailable"] += 1
            continue
        if right["tick"] != left["tick"] + 1:
            issues["tick-reset-or-gap"] += 1
        release_delta = right["release_time_ns"] - left["release_time_ns"]
        if release_delta <= 0:
            issues["nonmonotonic-release-clock"] += 1
        elif release_delta > NOMINAL_PERIOD_NS:
            issues["release-gap-longer-than-one-period"] += 1
        if right["sample_time_ns"] <= left["sample_time_ns"]:
            issues["nonmonotonic-sample-clock"] += 1
    return {
        "clock": "CLOCK_MONOTONIC",
        "scheduled_clock_field": "release_time_ns",
        "sample_clock_field": "sample_time_ns",
        "observed_timing_error_count": len(errors_ns),
        "maximum_absolute_sample_release_error_ns": max(errors_ns, default=None),
        "boundary_issue_counts": dict(sorted(issues.items())),
        # Removed from the emitted source audit after exact related-group nearest-
        # rank summaries are calculated in ``build_audit``.
        "_absolute_sample_release_errors_ns": errors_ns,
    }


def _finite_number(record: dict[str, Any], field: str) -> bool:
    """Return whether a field is a finite non-boolean numeric observation."""
    value = record.get(field)
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
    )


def _missingness_audit(records: list[dict[str, Any]]) -> dict[str, Any]:
    """Count exact scheduled and missing/invalid slots for both target contracts.

    A slot is one required signal at one scheduled telemetry sample. Position/rate
    slots require their state-validity bit; raw coordinate and voltage slots require
    their raw-validity bit. Validity-history fields and applied action/bridge are
    separate causal inputs and therefore receive their own slots.
    """
    validity_bits = {
        "arm_position_rad": int(Validity.ARM_POSITION),
        "pendulum_position_rad": int(Validity.PENDULUM_POSITION),
        "arm_velocity_rad_s": int(Validity.ARM_VELOCITY),
        "pendulum_velocity_rad_s": int(Validity.PENDULUM_VELOCITY),
    }
    missing = {
        "uncalibrated-raw-coordinate-only": Counter(),
        "calibrated-si": Counter(),
    }
    unrecorded_scheduled_samples = 0
    for left, right in zip(records, records[1:]):
        tick_gap = 0
        if isinstance(left.get("tick"), int) and isinstance(right.get("tick"), int):
            tick_gap = max(0, right["tick"] - left["tick"] - 1)
        release_gap = 0
        if isinstance(left.get("release_time_ns"), int) and isinstance(
            right.get("release_time_ns"), int
        ):
            delta = right["release_time_ns"] - left["release_time_ns"]
            if delta > NOMINAL_PERIOD_NS:
                release_gap = max(0, math.ceil(delta / NOMINAL_PERIOD_NS) - 1)
        # Tick and release gaps describe the same absent scheduled samples. Taking
        # the larger estimate avoids double counting while retaining either signal.
        unrecorded_scheduled_samples += max(tick_gap, release_gap)
    for record in records:
        raw_validity = int(record.get("raw_validity", 0))
        raw_checks = {
            "arm_encoder_count": bool(raw_validity & int(Validity.ARM_ENCODER))
            and _finite_number(record, "arm_count"),
            "pendulum_adc_count": bool(raw_validity & int(Validity.PENDULUM_ADC))
            and _finite_number(record, "pendulum_adc"),
            "battery_voltage_v": bool(raw_validity & int(Validity.BATTERY_VOLTAGE))
            and _finite_number(record, "battery_v"),
            "raw_validity_history": "raw_validity" in record,
            "applied_duty_sequence": _finite_number(record, "applied_duty")
            and abs(float(record["applied_duty"])) <= 1.0,
            "applied_bridge_sequence": isinstance(record.get("applied_bridge"), int)
            and not isinstance(record.get("applied_bridge"), bool),
        }
        for signal, valid in raw_checks.items():
            if not valid:
                missing["uncalibrated-raw-coordinate-only"][signal] += 1

        state_validity = int(record.get("state_validity", 0))
        si_checks = {
            field: bool(state_validity & bit) and _finite_number(record, field)
            for field, bit in validity_bits.items()
        }
        si_checks.update(
            {
                "state_validity_history": "state_validity" in record,
                "battery_voltage_v": raw_checks["battery_voltage_v"],
                "applied_duty_sequence": raw_checks["applied_duty_sequence"],
                "applied_bridge_sequence": raw_checks["applied_bridge_sequence"],
            }
        )
        for signal, valid in si_checks.items():
            if not valid:
                missing["calibrated-si"][signal] += 1

    contracts = {
        "uncalibrated-raw-coordinate-only": RAW_REQUIRED_SIGNALS,
        "calibrated-si": SI_REQUIRED_SIGNALS,
    }
    for contract, signals in contracts.items():
        for signal in signals:
            missing[contract][signal] += unrecorded_scheduled_samples
    return {
        contract: {
            "recorded_sample_count": len(records),
            "unrecorded_scheduled_sample_count": unrecorded_scheduled_samples,
            "scheduled_required_sample_slots": (
                len(records) + unrecorded_scheduled_samples
            )
            * len(signals),
            "missing_or_invalid_required_sample_slots": sum(missing[contract].values()),
            "missing_or_invalid_by_signal": {
                signal: missing[contract][signal] for signal in signals
            },
        }
        for contract, signals in contracts.items()
    }


def audit_source(source: dict[str, Any], archive_root: Path) -> dict[str, Any]:
    """Verify and audit one source while returning no physical sample values."""
    path = archive_root / source["logical_path"]
    if not path.is_file() or sha256_file(path) != source["sha256"]:
        raise AuditError(f"source hash differs: {source['source_id']}")
    if source["reader_id"] != SUPPORTED_READER:
        raise AuditError(f"unsupported reader: {source['source_id']}")

    metadata, telemetry, ancillary = _parse_source(path, source["source_id"])
    field_counts: Counter[str] = Counter()
    for record in telemetry:
        # ``Counter.update(mapping)`` would treat telemetry values as increments,
        # accidentally concatenating string fields and summing numeric samples.
        # Updating the key view counts only field presence as intended.
        field_counts.update(record.keys())
    scope, scope_reason = infer_plant_scope(
        source["related_group_id"], source["logical_path"]
    )
    metadata_parameter_fields = sorted(
        {
            field
            for record in metadata
            for field in PHYSICAL_PARAMETER_REFERENCE_FIELDS
            if field in record
        }
    )
    one_step, one_exclusions = derive_window_series(telemetry, scope, 1)
    short_horizon, short_exclusions = derive_window_series(telemetry, scope, 20)
    return {
        "source_id": source["source_id"],
        "source_sha256": source["sha256"],
        "logical_path": source["logical_path"],
        "related_group_id": source["related_group_id"],
        "reader_id": source["reader_id"],
        "reader_status": "supported",
        "telemetry_record_count": len(telemetry),
        "metadata_record_count": len(metadata),
        "ancillary_record_counts": dict(sorted(ancillary.items())),
        "telemetry_record_indexing": "zero-based-excluding-metadata-records",
        "field_presence_counts": dict(sorted(field_counts.items())),
        "field_units": {
            name: FIELD_UNITS[name]
            for name in sorted(FIELD_UNITS.keys() & field_counts.keys())
        },
        "signal_provenance": {
            "raw_coordinates": "measured",
            "state_coordinates": "estimated",
            "requested_action": "commanded",
            "applied_action": "applied",
            "battery_voltage": "measured-when-validity-bit-set",
            "physical_parameters": "unavailable-no-source-binding",
        },
        "plant_scope": scope,
        "plant_scope_provenance": scope_reason,
        "calibration_ids": source["calibration_ids"],
        "calibration_scope": (
            "calibrated-si"
            if source["calibration_ids"]
            else "uncalibrated-raw-coordinate-only"
        ),
        "physical_parameter_binding": {
            "status": "unavailable",
            "inventory_configuration_references": source.get(
                "configuration_references", []
            ),
            "metadata_parameter_reference_fields_present": metadata_parameter_fields,
            "reason": "no-complete-source-specific-physical-parameter-reference",
        },
        "timing": _timing_audit(telemetry),
        "missingness": _missingness_audit(telemetry),
        "window_series": {
            "one-step-5ms": encode_window_series(one_step),
            "short-horizon-100ms": encode_window_series(short_horizon),
        },
        "window_exclusions": {
            "one-step-5ms": dict(sorted(one_exclusions.items())),
            "short-horizon-100ms": dict(sorted(short_exclusions.items())),
        },
    }


def build_audit(
    inventory: dict[str, Any],
    protocol: dict[str, Any],
    archive_root: Path,
    inventory_path: Path,
) -> dict[str, Any]:
    """Audit the complete frozen inventory in stable declared source order."""
    sources = [audit_source(source, archive_root) for source in inventory["sources"]]
    grouped_errors: dict[str, list[int]] = {}
    grouped_missingness: dict[str, dict[str, Counter[str] | int]] = {}
    for source in sources:
        grouped_errors.setdefault(source["related_group_id"], []).extend(
            source["timing"].pop("_absolute_sample_release_errors_ns")
        )
        group = grouped_missingness.setdefault(source["related_group_id"], {})
        for contract, counts in source["missingness"].items():
            aggregate = group.setdefault(
                contract,
                {
                    "recorded_sample_count": 0,
                    "unrecorded_scheduled_sample_count": 0,
                    "scheduled_required_sample_slots": 0,
                    "missing_or_invalid_required_sample_slots": 0,
                    "missing_or_invalid_by_signal": Counter(),
                },
            )
            aggregate["recorded_sample_count"] += counts["recorded_sample_count"]
            aggregate["unrecorded_scheduled_sample_count"] += counts[
                "unrecorded_scheduled_sample_count"
            ]
            aggregate["scheduled_required_sample_slots"] += counts[
                "scheduled_required_sample_slots"
            ]
            aggregate["missing_or_invalid_required_sample_slots"] += counts[
                "missing_or_invalid_required_sample_slots"
            ]
            aggregate["missing_or_invalid_by_signal"].update(
                counts["missing_or_invalid_by_signal"]
            )
    group_timing = []
    for group_id in sorted(grouped_errors):
        ordered = sorted(grouped_errors[group_id])
        rank = max(1, (99 * len(ordered) + 99) // 100) if ordered else 0
        group_timing.append(
            {
                "related_group_id": group_id,
                "timing_error_count": len(ordered),
                "p99_absolute_sample_release_error_ns_nearest_rank": (
                    ordered[rank - 1] if ordered else None
                ),
            }
        )
    group_missingness = []
    for group_id in sorted(grouped_missingness):
        contracts = {}
        for contract, counts in grouped_missingness[group_id].items():
            scheduled = counts["scheduled_required_sample_slots"]
            missing = counts["missing_or_invalid_required_sample_slots"]
            contracts[contract] = {
                "recorded_sample_count": counts["recorded_sample_count"],
                "unrecorded_scheduled_sample_count": counts[
                    "unrecorded_scheduled_sample_count"
                ],
                "scheduled_required_sample_slots": scheduled,
                "missing_or_invalid_required_sample_slots": missing,
                "missing_fraction": missing / scheduled if scheduled else None,
                "missing_or_invalid_by_signal": dict(
                    sorted(counts["missing_or_invalid_by_signal"].items())
                ),
            }
        group_missingness.append({"related_group_id": group_id, "contracts": contracts})
    return {
        "schema_version": 2,
        "dataset_id": "s002-annotated-windows-v2",
        "status": "candidate",
        "evidence_class": "PhysicalDerived",
        "qualification_decisions_present": False,
        "protocol_canonical_sha256": canonical_sha256(protocol),
        "source_inventory_sha256": sha256_file(inventory_path),
        "source_count": len(sources),
        "related_group_count": len({item["related_group_id"] for item in sources}),
        "related_group_timing": group_timing,
        "related_group_missingness": group_missingness,
        "raw_bytes_modified": False,
        "window_target_contract": {
            "target_representation": "raw-coordinate-delta",
            "target_outputs": ["arm_count_delta", "pendulum_adc_delta"],
            "calibration_scope": "uncalibrated-raw-coordinate-only",
            "horizon_interval_counts": {
                "one-step-5ms": 1,
                "short-horizon-100ms": 20,
            },
        },
        "window_lineage_encoding": {
            "format": "zlib-base64-big-endian-IqqqH-v1",
            "fields": [
                "initial_record_index:uint32",
                "history_start_release_time_ns:int64",
                "initial_release_time_ns:int64",
                "endpoint_release_time_ns:int64",
                "annotation_vocabulary_index:uint16",
            ],
            "derived_record_bounds": "history=[initial-4,initial];endpoint=initial+horizon_interval_count",
        },
        "annotation_key_fields": [
            "initial_regime",
            "regime_crossing",
            "plant_scope",
            "battery_voltage_sequence_provenance",
            "initial_state_provenance",
            "physical_parameter_provenance",
            "applied_duty_direction",
            "absolute_applied_duty_bin",
            "measured_battery_voltage_half_volt_bin",
        ],
        "sources": sources,
    }


def generate_audit(
    inventory_path: Path,
    protocol_path: Path,
    schema_path: Path,
    archive_root: Path,
) -> dict[str, Any]:
    """Validate frozen inputs and return a deterministic complete audit value."""
    inventory = load_mapping(inventory_path)
    protocol = load_mapping(protocol_path)
    validate_protocol(protocol, load_mapping(schema_path), root=Path.cwd())
    if canonical_sha256(protocol) != EXPECTED_PROTOCOL_CANONICAL_SHA256:
        raise AuditError("protocol identity differs")
    expected = protocol["s001_boundary"]
    if len(inventory.get("sources", [])) != expected["source_count"]:
        raise AuditError("inventory source count differs from frozen boundary")
    groups = {source["related_group_id"] for source in inventory["sources"]}
    if len(groups) != expected["related_group_count"]:
        raise AuditError("inventory related-group count differs from frozen boundary")
    if (
        sha256_file(inventory_path)
        != expected["frozen_inputs"]["config/datasets/source_inventory.yaml"]
    ):
        raise AuditError("source inventory hash differs from frozen boundary")
    return build_audit(inventory, protocol, archive_root, inventory_path)


def main(argv: list[str] | None = None) -> int:
    """Parse paths, audit all frozen sources, and write stable YAML bytes."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--inventory", type=Path, default=Path("config/datasets/source_inventory.yaml")
    )
    parser.add_argument(
        "--protocol",
        type=Path,
        default=Path("config/datasets/s002_qualification_protocol.yaml"),
    )
    parser.add_argument(
        "--schema",
        type=Path,
        default=Path("config/schemas/dataset_qualification.schema.json"),
    )
    parser.add_argument(
        "--archive-root",
        type=Path,
        default=Path("data/raw/legacy-blue-control-telemetry-v1"),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("config/datasets/s002_annotated_windows.yaml"),
    )
    args = parser.parse_args(argv)
    audit = generate_audit(
        args.inventory, args.protocol, args.schema, args.archive_root
    )
    args.output.write_text(
        yaml.safe_dump(audit, sort_keys=False, allow_unicode=False), encoding="utf-8"
    )
    print(
        f"audited sources={audit['source_count']} "
        f"groups={audit['related_group_count']} sha256={canonical_sha256(audit)}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
