"""Prepare and validate the S006 A00 manual-calibration handoff.

This module deliberately has no GPIO, ADC, encoder, motor, SSH, or subprocess
interface.  It prepares the frozen trial order, validates dual-entered observation
documents, derives the small sensor-scale quantities whose equations are frozen,
and emits schema-complete blocked profiles before physical evidence exists.  A
blocked profile is negative evidence, not permission to run A10.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import math
import os
import re
import statistics
from datetime import datetime
from pathlib import Path
from typing import Any

import yaml

from pidpendulum.s006_contracts import (
    CALIBRATION_FIELD_CONTRACTS,
    DIRECT_PHYSICAL_UNITS,
    PLAN_PATH,
    ContractError,
    a00_randomized_order,
    load_mapping,
    profile_content_sha256,
    validate_calibration_profile,
    validate_physical_profile,
    validate_plan,
)

ADC_MODULUS = 4096
ANONYMOUS_ID_RE = re.compile(r"^[a-z0-9][a-z0-9._-]*$")
HEX_40_RE = re.compile(r"^[0-9a-f]{40}$")
HEX_64_RE = re.compile(r"^[0-9a-f]{64}$")


def _canonical_json(value: Any) -> str:
    """Serialize dual-entered evidence in the same stable form on every host."""
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True)


def _validate_bundle_metadata(document: dict[str, Any]) -> None:
    """Reject nonportable identities, PII-shaped text, and malformed provenance."""
    for field in ("bundle_id", "hardware_unit_id", "calibration_instance_id"):
        value = document[field]
        if not isinstance(value, str) or not ANONYMOUS_ID_RE.fullmatch(value):
            raise ContractError(f"A00 {field} is not an anonymous portable identity")
    if not HEX_40_RE.fullmatch(document["repository_commit"]):
        raise ContractError("A00 repository commit is not a 40-character SHA-1")
    if not HEX_64_RE.fullmatch(document["tool_sha256"]):
        raise ContractError("A00 tool identity is not a SHA-256")
    timestamp = document["captured_at_utc"]
    if not isinstance(timestamp, str) or not timestamp.endswith("Z"):
        raise ContractError("A00 capture timestamp must be UTC with Z suffix")
    try:
        datetime.fromisoformat(timestamp.removesuffix("Z") + "+00:00")
    except ValueError as error:
        raise ContractError("A00 capture timestamp is malformed") from error


def require_dual_entry(primary: dict[str, Any], verification: dict[str, Any]) -> None:
    """Reject manual transcription unless two independently entered documents match.

    The caller retains both original documents.  This function never merges,
    repairs, rounds, or chooses between conflicting observations.
    """
    if _canonical_json(primary) != _canonical_json(verification):
        raise ContractError("dual-entry observations differ")


def trial_plan(plan: dict[str, Any]) -> dict[str, Any]:
    """Return every precommitted A00 trial and its immutable randomization evidence."""
    validate_plan(plan)
    categories = plan["a00"]["randomization"]["categories"]
    return {
        "acquisition_id": plan["a00"]["acquisition_id"],
        "hardware_execution_authorized": False,
        "seed": plan["a00"]["randomization"]["seed"],
        "orders": {
            category: a00_randomized_order(plan, category) for category in categories
        },
        "powered_motor_reference_requires_separate_authorization": True,
    }


def repeated_scalar(
    values: list[float], *, minimum_count: int = 3
) -> tuple[float, float]:
    """Return median and maximum absolute residual for finite repeated readings."""
    if len(values) < minimum_count:
        raise ContractError(f"at least {minimum_count} repeated readings are required")
    if any(
        not isinstance(value, (int, float))
        or isinstance(value, bool)
        or not math.isfinite(value)
        for value in values
    ):
        raise ContractError("repeated readings must be finite numbers")
    estimate = float(statistics.median(values))
    uncertainty = max(abs(float(value) - estimate) for value in values)
    return estimate, uncertainty


def derive_encoder_scale(trials: list[dict[str, Any]]) -> tuple[float, int, float]:
    """Derive counts/revolution, sign, and repeatability from six ten-turn trials.

    Each trial records its precommitted ``trial_id``, declared physical direction,
    start/end counts, and independently counted revolutions.  Both directions must
    contain three trials and their count signs must be mutually consistent.
    """
    if len(trials) != 6:
        raise ContractError("encoder calibration requires exactly six trials")
    scales: list[float] = []
    positive_signs: set[int] = set()
    seen: set[str] = set()
    counts_by_direction = {"negative": 0, "positive": 0}
    for trial in trials:
        trial_id = trial["trial_id"]
        if trial_id in seen:
            raise ContractError("encoder trial IDs must be unique")
        seen.add(trial_id)
        direction = trial["direction"]
        if direction not in counts_by_direction:
            raise ContractError("encoder direction is invalid")
        revolutions = trial["revolutions"]
        delta = trial["end_count"] - trial["start_count"]
        if not isinstance(revolutions, (int, float)) or revolutions <= 0 or delta == 0:
            raise ContractError("encoder trial has invalid revolutions or zero delta")
        counts_by_direction[direction] += 1
        scales.append(abs(delta) / float(revolutions))
        direction_multiplier = 1 if direction == "positive" else -1
        positive_signs.add((1 if delta > 0 else -1) * direction_multiplier)
    if (
        counts_by_direction != {"negative": 3, "positive": 3}
        or len(positive_signs) != 1
    ):
        raise ContractError(
            "encoder trials do not provide consistent three-by-direction evidence"
        )
    estimate, residual = repeated_scalar(scales, minimum_count=6)
    return estimate, positive_signs.pop(), residual


def _circular_delta(end: float, start: float, modulus: int = ADC_MODULUS) -> float:
    """Return the shortest signed raw-count displacement on a modular ADC circle."""
    return (end - start + modulus / 2) % modulus - modulus / 2


def derive_adc_scale(
    reference_counts: dict[int, list[float]],
) -> tuple[float, int, float]:
    """Derive ADC counts/radian and sign from repeated four-cardinal references.

    Three readings are required at each of 0, 90, 180, and 270 degrees.  The
    estimator uses adjacent modular differences, so the count wrap is not treated
    as the physical dead zone.  Dead-zone intervals remain separately measured and
    are never interpolated here.
    """
    if set(reference_counts) != {0, 90, 180, 270}:
        raise ContractError("ADC references must contain 0, 90, 180, and 270 degrees")
    means: dict[int, float] = {}
    residuals: list[float] = []
    for angle, values in reference_counts.items():
        means[angle], residual = repeated_scalar(values)
        residuals.append(residual)
    quarter_deltas = [
        _circular_delta(means[90], means[0]),
        _circular_delta(means[180], means[90]),
        _circular_delta(means[270], means[180]),
        _circular_delta(means[0], means[270]),
    ]
    signs = {1 if delta > 0 else -1 for delta in quarter_deltas if delta != 0}
    if len(signs) != 1:
        raise ContractError("ADC cardinal references have inconsistent direction")
    scale, _scale_residual = repeated_scalar(
        [abs(delta) / (math.pi / 2) for delta in quarter_deltas], minimum_count=4
    )
    # Repeatability is reported in raw counts by the frozen profile contract;
    # scale uncertainty has different units and must not be mixed into it.
    return scale, signs.pop(), max(residuals)


def _unavailable_item(
    *, hardware_unit_id: str, units: str, method: str, provenance: str
) -> dict[str, Any]:
    """Create an explicit unavailable item without inventing a numeric default."""
    return {
        "status": "unavailable",
        "value": None,
        "units": units,
        "method": method,
        "provenance": provenance,
        "uncertainty": None,
        "hardware_unit_id": hardware_unit_id,
    }


def blocked_profiles(
    plan: dict[str, Any], *, hardware_unit_id: str, calibration_instance_id: str
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Build schema-complete blocked profiles before an authorized A00 session.

    The returned hashes cover the complete canonical documents.  These profiles
    intentionally fail the A10 completeness gate and may be replaced only from a
    retained, dual-entered observation bundle.
    """
    validate_plan(plan)
    provenance = "results/s002-acquisition/a00/not-collected"
    channels: dict[str, Any] = {}
    for channel, fields in CALIBRATION_FIELD_CONTRACTS.items():
        channels[channel] = {
            "calibration_instance_id": calibration_instance_id,
            "reference_configuration": "not-collected-output-disabled-preflight",
            "measurements": {
                name: _unavailable_item(
                    hardware_unit_id=hardware_unit_id,
                    units=units,
                    method=f"s006-a00-{name}-v1",
                    provenance=provenance,
                )
                for name, (_, units) in fields.items()
            },
            "exclusions": [],
            "repeatability": {
                "repetition_count": 3,
                "maximum_residual": 0.0,
                "units": "count",
            },
        }
    orders = trial_plan(plan)["orders"]
    calibration = {
        "schema_version": 1,
        "profile_id": plan["a00"]["profile_ids"]["calibration"],
        "revision": 1,
        "status": "blocked",
        "hardware_unit_id": hardware_unit_id,
        "created_from_bundle": "results/s002-acquisition/calibration-profile-v1/",
        "channels": channels,
        "randomization_evidence": {
            "seed": plan["a00"]["randomization"]["seed"],
            "generated_orders": orders,
            # The frozen schema requires a position for every planned trial even
            # before collection.  Explicit status records preserve that shape
            # without falsely claiming that any observation was completed.
            "completed_orders": {
                name: [
                    {**copy.deepcopy(trial), "completion_status": "not-collected"}
                    for trial in ordered_trials
                ]
                for name, ordered_trials in orders.items()
            },
        },
        "sha256": "",
    }
    calibration["sha256"] = profile_content_sha256(calibration)

    parameters = {
        name: _unavailable_item(
            hardware_unit_id=hardware_unit_id,
            units=DIRECT_PHYSICAL_UNITS[name],
            method=(
                "conventional-standard-gravity-CGPM-1901"
                if name == "gravity_m_s2"
                else f"s006-a00-{name}-v1"
            ),
            provenance="CGPM-1901" if name == "gravity_m_s2" else provenance,
        )
        for name in plan["a00"]["required_physical_parameter_fields"]
    }
    physical = {
        "schema_version": 1,
        "profile_id": plan["a00"]["profile_ids"]["physical"],
        "revision": 1,
        "status": "blocked",
        "hardware_unit_id": hardware_unit_id,
        "parameter_class": "direct-physical-v1",
        "parameters": parameters,
        "fit_protocol_id": None,
        "source_group_ids": [],
        "limitations": [
            "A00 observations are not collected; A10 is blocked.",
            "This profile grants no hardware authority or physical claim.",
        ],
        "sha256": "",
    }
    physical["sha256"] = profile_content_sha256(physical)
    validate_calibration_profile(calibration, plan)
    validate_physical_profile(physical, plan)
    return calibration, physical


def validate_complete_pair(
    calibration: dict[str, Any], physical: dict[str, Any], plan: dict[str, Any]
) -> None:
    """Apply frozen semantic gates and reject a non-complete A10 handoff."""
    validate_calibration_profile(calibration, plan)
    validate_physical_profile(physical, plan)
    if calibration["status"] != "complete" or physical["status"] != "complete":
        raise ContractError("A00 profiles are not complete; A10 remains blocked")
    if calibration["hardware_unit_id"] != physical["hardware_unit_id"]:
        raise ContractError("A00 profile hardware identities differ")


def _require_trial_order(
    observations: list[dict[str, Any]], plan: dict[str, Any], category: str
) -> None:
    """Reject an observation list that does not match every frozen trial position."""
    expected = [item["trial_id"] for item in a00_randomized_order(plan, category)]
    if [item.get("trial_id") for item in observations] != expected:
        raise ContractError(f"{category} trial IDs/order differ from frozen plan")


def _profile_item(
    status: str,
    value: Any,
    units: str,
    method: str,
    provenance: str,
    uncertainty: float,
    hardware_unit_id: str,
) -> dict[str, Any]:
    """Assemble one profile item without implicit units, provenance, or ownership."""
    return {
        "status": status,
        "value": value,
        "units": units,
        "method": method,
        "provenance": provenance,
        "uncertainty": uncertainty,
        "hardware_unit_id": hardware_unit_id,
    }


def finalize_observations(
    primary: dict[str, Any], verification: dict[str, Any], plan: dict[str, Any]
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Create complete profiles from exact dual-entered retained A00 observations.

    The function has no hardware interface.  It requires all repeated readings,
    rejects unavailable or invented fields, and derives every scalar as a median
    with maximum-residual uncertainty.  Both original input documents remain raw
    evidence and are never corrected here.
    """
    validate_plan(plan)
    require_dual_entry(primary, verification)
    required = {
        "schema_version",
        "bundle_id",
        "hardware_unit_id",
        "calibration_instance_id",
        "captured_at_utc",
        "repository_commit",
        "tool_sha256",
        "encoder_trials",
        "encoder_zero_reference_counts",
        "adc_trials",
        "dead_zone_intervals",
        "physical_parameter_repetitions",
    }
    if set(primary) != required or primary["schema_version"] != 1:
        raise ContractError("A00 observation document fields differ")
    _validate_bundle_metadata(primary)
    hardware_id = primary["hardware_unit_id"]
    instance_id = primary["calibration_instance_id"]
    if not isinstance(hardware_id, str) or not hardware_id or not instance_id:
        raise ContractError("A00 hardware/calibration identity is missing")
    provenance = (
        f"results/s002-acquisition/a00/{primary['bundle_id']}/observations-primary.yaml"
    )

    encoder_trials = primary["encoder_trials"]
    _require_trial_order(encoder_trials, plan, "encoder_directions")
    encoder_scale, encoder_sign, encoder_residual = derive_encoder_scale(encoder_trials)
    zero, zero_uncertainty = repeated_scalar(primary["encoder_zero_reference_counts"])
    if not zero.is_integer():
        raise ContractError("encoder zero-reference median is not an integer")

    adc_trials = primary["adc_trials"]
    _require_trial_order(adc_trials, plan, "adc_direction_angle_pairs")
    references: dict[int, list[float]] = {0: [], 90: [], 180: [], 270: []}
    for trial in adc_trials:
        if trial.get("direction") not in {"negative", "positive"}:
            raise ContractError("ADC trial direction is invalid")
        references[trial["angle_deg"]].append(trial["raw_count"])
    adc_scale, adc_sign, adc_residual = derive_adc_scale(references)
    hanging, hanging_uncertainty = repeated_scalar(references[0], minimum_count=6)
    if not hanging.is_integer():
        raise ContractError("ADC hanging-reference median is not an integer")
    dead_zones = primary["dead_zone_intervals"]
    if not isinstance(dead_zones, list) or not dead_zones:
        raise ContractError("measured ADC dead-zone evidence is required")
    if any(
        not isinstance(interval, list)
        or len(interval) != 2
        or not all(isinstance(value, (int, float)) for value in interval)
        or interval[0] > interval[1]
        for interval in dead_zones
    ):
        raise ContractError("ADC dead-zone interval is invalid")

    arm_values = {
        "counts_per_revolution": ("derived", encoder_scale, encoder_residual),
        "coordinate_sign": ("derived", encoder_sign, 0.0),
        "zero_reference_count": ("measured", int(zero), zero_uncertainty),
    }
    adc_values = {
        "counts_per_radian": ("derived", adc_scale, adc_residual),
        "coordinate_sign": ("derived", adc_sign, 0.0),
        "hanging_reference_count": (
            "measured",
            int(hanging),
            hanging_uncertainty,
        ),
        "dead_zone_intervals": ("measured", dead_zones, 0.0),
        "maximum_repeatability_residual_count": ("derived", adc_residual, 0.0),
    }

    def channel(name: str, values: dict[str, tuple[str, Any, float]]) -> dict[str, Any]:
        """Assemble a channel with exact methods and measured dead-zone exclusions."""
        return {
            "calibration_instance_id": instance_id,
            "reference_configuration": (
                "ten-revolution-traversal"
                if name == "arm_encoder"
                else "hanging-down-cardinal-references"
            ),
            "measurements": {
                field: _profile_item(
                    status,
                    value,
                    CALIBRATION_FIELD_CONTRACTS[name][field][1],
                    f"s006-a00-{field}-v1",
                    provenance,
                    uncertainty,
                    hardware_id,
                )
                for field, (status, value, uncertainty) in values.items()
            },
            "exclusions": (
                [
                    {
                        "minimum_raw": interval[0],
                        "maximum_raw": interval[1],
                        "reason": "measured ADC dead zone; interpolation forbidden",
                    }
                    for interval in dead_zones
                ]
                if name == "pendulum_adc"
                else []
            ),
            "repeatability": {
                "repetition_count": 3,
                "maximum_residual": (
                    encoder_residual if name == "arm_encoder" else adc_residual
                ),
                "units": "count",
            },
        }

    orders = trial_plan(plan)["orders"]
    calibration = {
        "schema_version": 1,
        "profile_id": plan["a00"]["profile_ids"]["calibration"],
        "revision": 1,
        "status": "complete",
        "hardware_unit_id": hardware_id,
        "created_from_bundle": f"results/s002-acquisition/a00/{primary['bundle_id']}/",
        "channels": {
            "arm_encoder": channel("arm_encoder", arm_values),
            "pendulum_adc": channel("pendulum_adc", adc_values),
        },
        "randomization_evidence": {
            "seed": plan["a00"]["randomization"]["seed"],
            "generated_orders": orders,
            "completed_orders": orders,
        },
        "sha256": "",
    }
    calibration["sha256"] = profile_content_sha256(calibration)

    repeated = primary["physical_parameter_repetitions"]
    physical_names = plan["a00"]["required_physical_parameter_fields"]
    if set(repeated) != set(physical_names):
        raise ContractError("physical parameter fields differ from frozen plan")
    derived_names = {
        "arm_inertia_kg_m2",
        "pendulum_pivot_inertia_kg_m2",
        "gravity_m_s2",
        "pendulum_coordinate_sign",
        "torque_constant_n_m_a",
        "back_emf_v_s_rad",
        "driver_resistance_ohm",
        "brake_resistance_ohm",
    }
    parameters: dict[str, Any] = {}
    for name in physical_names:
        value, uncertainty = repeated_scalar(repeated[name])
        method = f"s006-a00-{name}-v1"
        item_provenance = provenance
        if name == "gravity_m_s2":
            if any(candidate != 9.80665 for candidate in repeated[name]):
                raise ContractError(
                    "gravity differs from conventional standard gravity"
                )
            method, item_provenance = (
                "conventional-standard-gravity-CGPM-1901",
                "CGPM-1901",
            )
        if name == "pendulum_coordinate_sign":
            if value != adc_sign or value not in {-1, 1}:
                raise ContractError("physical pendulum sign differs from calibration")
            value = int(value)
        parameters[name] = _profile_item(
            "derived" if name in derived_names else "measured",
            value,
            DIRECT_PHYSICAL_UNITS[name],
            method,
            item_provenance,
            uncertainty,
            hardware_id,
        )
    physical = {
        "schema_version": 1,
        "profile_id": plan["a00"]["profile_ids"]["physical"],
        "revision": 1,
        "status": "complete",
        "hardware_unit_id": hardware_id,
        "parameter_class": "direct-physical-v1",
        "parameters": parameters,
        "fit_protocol_id": None,
        "source_group_ids": [],
        "limitations": [
            "Direct A00 profile only; not an effective trajectory fit.",
            "No validation, holdout, or controller-performance claim follows.",
        ],
        "sha256": "",
    }
    physical["sha256"] = profile_content_sha256(physical)
    validate_complete_pair(calibration, physical, plan)
    return calibration, physical


def _sha256(path: Path) -> str:
    """Return the immutable byte identity of one retained observation file."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def finalize_to_disk(
    primary_path: Path,
    verification_path: Path,
    bundle_directory: Path,
    calibration_output: Path,
    physical_output: Path,
    plan: dict[str, Any],
) -> dict[str, Any]:
    """Retain dual entries and complete profiles without overwriting any output."""
    if any(
        path.exists()
        for path in (bundle_directory, calibration_output, physical_output)
    ):
        raise ContractError("refusing to overwrite retained A00 output")
    primary, verification = load_mapping(primary_path), load_mapping(verification_path)
    calibration, physical = finalize_observations(primary, verification, plan)
    staging = bundle_directory.with_name(f".{bundle_directory.name}.staging")
    if staging.exists():
        raise ContractError("A00 staging path already exists")
    staging.mkdir(parents=True)
    try:
        retained = []
        for source, name in (
            (primary_path, "observations-primary.yaml"),
            (verification_path, "observations-verification.yaml"),
        ):
            destination = staging / name
            destination.write_bytes(source.read_bytes())
            retained.append(
                {
                    "path": name,
                    "sha256": _sha256(destination),
                    "size_bytes": destination.stat().st_size,
                }
            )
        manifest = {
            "schema_version": 1,
            "bundle_id": primary["bundle_id"],
            "evidence_class": "PhysicalRaw",
            "hardware_execution_authorized": False,
            "hardware_unit_id": primary["hardware_unit_id"],
            "calibration_instance_id": primary["calibration_instance_id"],
            "repository_commit": primary["repository_commit"],
            "tool_sha256": primary["tool_sha256"],
            "files": retained,
            "calibration_profile_sha256": calibration["sha256"],
            "physical_profile_sha256": physical["sha256"],
        }
        (staging / "manifest.yaml").write_text(
            yaml.safe_dump(manifest, sort_keys=False), encoding="utf-8"
        )
        bundle_directory.parent.mkdir(parents=True, exist_ok=True)
        os.replace(staging, bundle_directory)
        _write_yaml(calibration_output, calibration)
        _write_yaml(physical_output, physical)
    except Exception:
        if staging.exists():
            for child in staging.iterdir():
                child.unlink()
            staging.rmdir()
        raise
    return manifest


def _write_yaml(path: Path, document: dict[str, Any]) -> None:
    """Write one new profile without overwriting retained evidence."""
    if path.exists():
        raise ContractError(f"refusing to overwrite profile: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")


def _parse_args() -> argparse.Namespace:
    """Parse hardware-free A00 planning and validation commands."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, default=PLAN_PATH)
    subparsers = parser.add_subparsers(dest="command", required=True)
    subparsers.add_parser("plan", help="print the immutable manual trial order")
    blocked = subparsers.add_parser(
        "blocked-profiles", help="write unavailable profiles"
    )
    blocked.add_argument("--hardware-unit-id", required=True)
    blocked.add_argument("--calibration-instance-id", required=True)
    blocked.add_argument("--calibration-output", required=True, type=Path)
    blocked.add_argument("--physical-output", required=True, type=Path)
    validate = subparsers.add_parser(
        "validate", help="validate an A10-ready profile pair"
    )
    validate.add_argument("--calibration", required=True, type=Path)
    validate.add_argument("--physical", required=True, type=Path)
    finalize = subparsers.add_parser(
        "finalize", help="retain dual entries and create complete profiles"
    )
    finalize.add_argument("--primary", required=True, type=Path)
    finalize.add_argument("--verification", required=True, type=Path)
    finalize.add_argument("--bundle-output", required=True, type=Path)
    finalize.add_argument("--calibration-output", required=True, type=Path)
    finalize.add_argument("--physical-output", required=True, type=Path)
    return parser.parse_args()


def main() -> int:
    """Run a hardware-free command, returning zero only for a valid result."""
    args = _parse_args()
    plan = load_mapping(args.plan)
    if args.command == "plan":
        print(yaml.safe_dump(trial_plan(plan), sort_keys=False), end="")
        return 0
    if args.command == "blocked-profiles":
        calibration, physical = blocked_profiles(
            plan,
            hardware_unit_id=args.hardware_unit_id,
            calibration_instance_id=args.calibration_instance_id,
        )
        _write_yaml(args.calibration_output, calibration)
        _write_yaml(args.physical_output, physical)
        return 0
    if args.command == "finalize":
        finalize_to_disk(
            args.primary,
            args.verification,
            args.bundle_output,
            args.calibration_output,
            args.physical_output,
            plan,
        )
        return 0
    calibration = load_mapping(args.calibration)
    physical = load_mapping(args.physical)
    validate_complete_pair(calibration, physical, plan)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
