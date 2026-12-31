"""Versioned semantic validation and deterministic scheduling for S006.

JSON Schema validates document shape. This module validates the consequential
cross-field rules that schemas cannot express economically and is the mandatory
entry point for every later S006 producer or consumer. It performs no hardware I/O.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import math
import statistics
from pathlib import Path
from typing import Any

import jsonschema
import yaml

ROOT = Path(__file__).parents[2]
PLAN_PATH = ROOT / "config/experiments/s006_a00_a10.yaml"
PLAN_SCHEMA_PATH = ROOT / "config/schemas/s006_acquisition_plan.schema.json"
CALIBRATION_SCHEMA_PATH = ROOT / "config/schemas/s006_calibration_profile.schema.json"
PHYSICAL_SCHEMA_PATH = (
    ROOT / "config/schemas/s006_physical_parameter_profile.schema.json"
)
MANIFEST_SCHEMA_PATH = ROOT / "config/schemas/s006_acquisition_manifest.schema.json"

# This identity excludes only the lifecycle status, allowing WS02 to change
# ``candidate`` to ``frozen`` without changing scientific meaning. Every other
# plan byte represented by the canonical mapping remains consequential.
EXPECTED_PLAN_CONTRACT_SHA256 = (
    "72d5b102b56436221af496f53f13b0de405edcc829781b0bde9700783830a9f7"
)

CALIBRATION_FIELD_CONTRACTS: dict[str, dict[str, tuple[str, str]]] = {
    "arm_encoder": {
        "counts_per_revolution": ("positive-number", "count/revolution"),
        "coordinate_sign": ("sign", "1"),
        "zero_reference_count": ("integer", "count"),
    },
    "pendulum_adc": {
        "counts_per_radian": ("positive-number", "count/rad"),
        "coordinate_sign": ("sign", "1"),
        "hanging_reference_count": ("integer", "count"),
        "dead_zone_intervals": ("interval-list", "count"),
        "maximum_repeatability_residual_count": ("nonnegative-number", "count"),
    },
}

CALIBRATION_FIELD_STATUS = {
    "counts_per_revolution": "derived",
    "coordinate_sign": "derived",
    "zero_reference_count": "measured",
    "counts_per_radian": "derived",
    "hanging_reference_count": "measured",
    "dead_zone_intervals": "measured",
    "maximum_repeatability_residual_count": "derived",
}

DIRECT_PHYSICAL_UNITS = {
    "arm_inertia_kg_m2": "kg*m2",
    "pendulum_mass_kg": "kg",
    "arm_radius_m": "m",
    "pendulum_com_m": "m",
    "pendulum_length_m": "m",
    "pendulum_pivot_inertia_kg_m2": "kg*m2",
    "arm_viscous_friction_n_m_s": "N*m*s/rad",
    "pendulum_viscous_friction_n_m_s": "N*m*s/rad",
    "pendulum_coulomb_friction_n_m": "N*m",
    "pendulum_coulomb_smoothing_rad_s": "rad/s",
    "gravity_m_s2": "m/s2",
    "pendulum_coordinate_sign": "1",
    "resistance_ohm": "ohm",
    "torque_constant_n_m_a": "N*m/A",
    "back_emf_v_s_rad": "V*s/rad",
    "reduction_ratio": "1",
    "driver_resistance_ohm": "ohm",
    "brake_resistance_ohm": "ohm",
}

DIRECT_DERIVED_FIELDS = {
    "arm_inertia_kg_m2",
    "pendulum_pivot_inertia_kg_m2",
    "gravity_m_s2",
    "pendulum_coordinate_sign",
    "torque_constant_n_m_a",
    "back_emf_v_s_rad",
    "driver_resistance_ohm",
    "brake_resistance_ohm",
}


class ContractError(ValueError):
    """Report an S006 semantic violation before evidence can be consumed."""


def load_mapping(path: Path) -> dict[str, Any]:
    """Load a YAML/JSON mapping using UTF-8 and reject another top-level type."""
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(document, dict):
        raise ContractError(f"expected mapping: {path}")
    return document


def canonical_sha256(
    document: dict[str, Any], *, exclude: set[str] | None = None
) -> str:
    """Hash canonical JSON after removing named top-level self/lifecycle fields."""
    payload = copy.deepcopy(document)
    for name in exclude or set():
        payload.pop(name, None)
    encoded = json.dumps(
        payload, sort_keys=True, separators=(",", ":"), ensure_ascii=True
    ).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def profile_content_sha256(profile: dict[str, Any]) -> str:
    """Hash a profile's canonical content while excluding its self-hash field."""
    return canonical_sha256(profile, exclude={"sha256"})


def _schema_validate(instance: dict[str, Any], schema_path: Path) -> None:
    """Apply the declared Draft 2020-12 schema before semantic validation."""
    schema = json.loads(schema_path.read_text(encoding="utf-8"))
    jsonschema.Draft202012Validator(schema).validate(instance)


def _require(condition: bool, message: str) -> None:
    """Raise one stable validation error when a frozen condition is false."""
    if not condition:
        raise ContractError(message)


def validate_plan(plan: dict[str, Any]) -> None:
    """Validate exact S006 scientific meaning, identities, and authority limits."""
    _schema_validate(plan, PLAN_SCHEMA_PATH)
    actual = canonical_sha256(plan, exclude={"status"})
    _require(
        actual == EXPECTED_PLAN_CONTRACT_SHA256,
        f"S006 contract identity mismatch: {actual}",
    )
    _require(plan["planning_only"] is True, "plan must remain planning-only")
    _require(
        plan["hardware_execution_authorized"] is False,
        "plan cannot authorize hardware",
    )
    for key, relative in {
        "s002_gap_matrix_sha256": "config/experiments/s002_data_gap_matrix.yaml",
        "s002_protocol_sha256": "config/datasets/s002_qualification_protocol.yaml",
        "s002_final_review_sha256": "docs/reviews/S002-final-review.md",
        "runtime_envelope_sha256": "config/runtime/blue_powered_hybrid_effective_v2.yaml",
        "prior_characterization_envelope_sha256": "config/motor_system_id/detached_arm_steady_decay.yaml",
        "characterization_runtime_sha256": "hardware/beaglebone_blue/runtime/src/characterization_main.cpp",
    }.items():
        observed = hashlib.sha256((ROOT / relative).read_bytes()).hexdigest()
        _require(plan["inputs"][key] == observed, f"bound input changed: {relative}")


def _required_calibration_measurements(plan: dict[str, Any]) -> dict[str, set[str]]:
    """Return exact channel measurement names derived from the frozen A00 plan."""
    methods = plan["a00"]["methods"]
    return {
        "arm_encoder": set(methods["arm_encoder"]["outputs"]),
        "pendulum_adc": set(methods["pendulum_adc"]["outputs"]),
    }


def _usable_value(item: dict[str, Any], statuses: set[str]) -> bool:
    """Recognize a value with permitted provenance and explicit uncertainty."""
    return (
        item["status"] in statuses
        and item["value"] is not None
        and item["uncertainty"] is not None
        and bool(item["units"])
        and bool(item["method"])
        and bool(item["provenance"])
    )


def _finite_number(value: Any) -> bool:
    """Accept only finite real numbers; Boolean values are not measurements."""
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def _value_matches(kind: str, value: Any) -> bool:
    """Apply one named A00 value-shape rule without producer-side coercion."""
    if kind == "positive-number":
        return _finite_number(value) and value > 0
    if kind == "nonnegative-number":
        return _finite_number(value) and value >= 0
    if kind == "integer":
        return isinstance(value, int) and not isinstance(value, bool)
    if kind == "sign":
        return value in {-1, 1} and not isinstance(value, bool)
    if kind == "interval-list":
        return isinstance(value, list) and all(
            isinstance(pair, list)
            and len(pair) == 2
            and all(_finite_number(endpoint) for endpoint in pair)
            and pair[0] <= pair[1]
            for pair in value
        )
    raise ContractError(f"unknown field value contract: {kind}")


def _validate_profile_item(
    item: dict[str, Any],
    *,
    status: str,
    units: str,
    hardware_unit_id: str,
    value_kind: str,
    method: str,
    provenance_prefix: str,
) -> None:
    """Validate value shape, dimensions, method lineage, and hardware ownership."""
    _require(_usable_value(item, {status}), "profile contains unusable field")
    _require(
        _value_matches(value_kind, item["value"]), "profile field has wrong value type"
    )
    _require(item["units"] == units, "profile field has wrong units")
    _require(
        item["hardware_unit_id"] == hardware_unit_id, "profile field hardware differs"
    )
    _require(item["method"] == method, "profile field has unapproved method")
    _require(
        item["provenance"].startswith(provenance_prefix),
        "profile field has unapproved provenance",
    )
    _require(
        _finite_number(item["uncertainty"]) and item["uncertainty"] >= 0,
        "profile uncertainty invalid",
    )


def validate_calibration_profile(profile: dict[str, Any], plan: dict[str, Any]) -> None:
    """Reject incomplete or self-inconsistent calibration profiles marked complete."""
    _schema_validate(profile, CALIBRATION_SCHEMA_PATH)
    _require(
        profile["sha256"] == profile_content_sha256(profile),
        "calibration profile content hash mismatch",
    )
    if profile["status"] != "complete":
        return
    expected = _required_calibration_measurements(plan)
    for channel, names in expected.items():
        measurements = profile["channels"][channel]["measurements"]
        _require(set(measurements) == names, f"calibration fields differ: {channel}")
        _require(
            set(CALIBRATION_FIELD_CONTRACTS[channel]) == names,
            f"calibration field contract differs: {channel}",
        )
        for name in names:
            kind, units = CALIBRATION_FIELD_CONTRACTS[channel][name]
            _validate_profile_item(
                measurements[name],
                status=CALIBRATION_FIELD_STATUS[name],
                units=units,
                hardware_unit_id=profile["hardware_unit_id"],
                value_kind=kind,
                method=f"s006-a00-{name}-v1",
                provenance_prefix="results/s002-acquisition/a00/",
            )
    evidence = profile["randomization_evidence"]
    _require(
        evidence["seed"] == plan["a00"]["randomization"]["seed"],
        "A00 evidence seed differs",
    )
    for category in plan["a00"]["randomization"]["categories"]:
        expected_order = a00_randomized_order(plan, category)
        _require(
            evidence["generated_orders"][category] == expected_order,
            f"A00 generated order differs: {category}",
        )
        _require(
            evidence["completed_orders"][category] == expected_order,
            f"A00 completed order differs: {category}",
        )


def _effective_parameter_names(plan: dict[str, Any]) -> set[str]:
    """Expand the fourteen per-scope names into the exact 28 fitted profile keys."""
    fitting = plan["fitting_protocol"]
    base = [
        name
        for category in fitting["parameter_vector_per_scope"].values()
        for name in category
    ]
    return {f"{scope}.{name}" for scope in fitting["parameter_scopes"] for name in base}


def validate_physical_profile(profile: dict[str, Any], plan: dict[str, Any]) -> None:
    """Enforce exact direct-v1 or effective-v2 fields and usable provenance states."""
    _schema_validate(profile, PHYSICAL_SCHEMA_PATH)
    _require(
        profile["sha256"] == profile_content_sha256(profile),
        "physical profile content hash mismatch",
    )
    if profile["status"] not in {"complete", "candidate"}:
        return
    if profile["parameter_class"] == "direct-physical-v1":
        expected = set(plan["a00"]["required_physical_parameter_fields"])
        _require(
            profile.get("fit_protocol_id") is None,
            "direct profile cannot name fit protocol",
        )
        _require(
            profile.get("source_group_ids", []) == [],
            "direct profile cannot name fit groups",
        )
    else:
        expected = _effective_parameter_names(plan)
        _require(
            profile["fit_protocol_id"] == plan["fitting_protocol"]["protocol_id"],
            "effective profile has wrong fit protocol",
        )
        _require(
            profile.get("source_group_ids")
            == plan["fitting_protocol"]["preprocessing"]["fit_groups_only"],
            "effective profile has wrong fit-group lineage",
        )
    _require(set(profile["parameters"]) == expected, "physical profile fields differ")
    for name, item in profile["parameters"].items():
        if profile["parameter_class"] == "direct-physical-v1":
            units = DIRECT_PHYSICAL_UNITS[name]
            kind = "sign" if name == "pendulum_coordinate_sign" else "positive-number"
            status = "derived" if name in DIRECT_DERIVED_FIELDS else "measured"
            method = (
                "conventional-standard-gravity-CGPM-1901"
                if name == "gravity_m_s2"
                else f"s006-a00-{name}-v1"
            )
            provenance_prefix = (
                "CGPM-1901"
                if name == "gravity_m_s2"
                else "results/s002-acquisition/a00/"
            )
        else:
            units = (
                "rad/s2/(V*duty)"
                if "drive_gain" in name
                else "1/s"
                if "decay" in name
                else "rad/s2"
            )
            kind = "nonnegative-number"
            status = "fitted"
            method = "s006-a11-effective-fit-v1"
            provenance_prefix = "results/s002-acquisition/a11/"
        _validate_profile_item(
            item,
            status=status,
            units=units,
            hardware_unit_id=profile["hardware_unit_id"],
            value_kind=kind,
            method=method,
            provenance_prefix=provenance_prefix,
        )


def a00_randomized_order(plan: dict[str, Any], category: str) -> list[Any]:
    """Order every repeated A00 trial, not merely each unique factor level."""
    repetitions = plan["a00"]["repetitions"]
    values = {
        "encoder_directions": [
            {
                "trial_id": f"encoder-{direction}-r{repetition:02d}",
                "direction": direction,
                "repetition": repetition,
            }
            for direction in plan["a00"]["methods"]["arm_encoder"]["directions"]
            for repetition in range(
                1, repetitions["encoder_revolutions_each_direction"] + 1
            )
        ],
        "adc_direction_angle_pairs": [
            {
                "trial_id": f"adc-{direction}-{angle:03d}-r{repetition:02d}",
                "direction": direction,
                "angle_deg": angle,
                "repetition": repetition,
            }
            for direction in plan["a00"]["methods"]["pendulum_adc"]["directions"]
            for angle in plan["a00"]["methods"]["pendulum_adc"]["reference_angles_deg"]
            for repetition in range(
                1, repetitions["adc_reference_passes_each_direction"] + 1
            )
        ],
    }[category]
    seed = plan["a00"]["randomization"]["seed"]
    return sorted(
        values,
        key=lambda value: hashlib.sha256(
            f"{seed}:{category}:{json.dumps(value, separators=(',', ':'))}".encode()
        ).digest(),
    )


def construct_phase_blocks(
    plan: dict[str, Any], group_id: str, phase: str
) -> list[dict[str, Any]]:
    """Construct stable block IDs and factors without relying on language PRNG state."""
    design = plan["action_design"]
    blocks: list[dict[str, Any]] = []
    for repetition in range(1, design["repetitions_per_group_combination"] + 1):
        for direction in design["directions"]:
            direction_id = "neg" if direction < 0 else "pos"
            for duty in design["applied_duty_fractions"]:
                duty_id = f"d{round(duty * 100):03d}"
                for bridge in design["terminal_bridge_modes"]:
                    block_id = (
                        f"{group_id}:{phase}:r{repetition:02d}:"
                        f"{direction_id}:{duty_id}:{bridge}"
                    )
                    blocks.append(
                        {
                            "block_id": block_id,
                            "group_id": group_id,
                            "phase": phase,
                            "repetition": repetition,
                            "direction": direction,
                            "absolute_duty": duty,
                            "terminal_bridge_mode": bridge,
                        }
                    )
    return blocks


def random_priority(batch_seed: int, stratum: str, block_id: str) -> int:
    """Return the frozen unsigned SHA-256 tie-break priority for one block."""
    token = f"{batch_seed}:{stratum}:{block_id}".encode()
    return int.from_bytes(hashlib.sha256(token).digest(), "big")


def scheduler_decision(
    plan: dict[str, Any],
    batch_id: str,
    stratum: str,
    pending: list[dict[str, Any]],
    counts: dict[tuple[str, Any], int],
) -> dict[str, Any]:
    """Return the complete replayable decision record for one pending-block set."""
    batch = next(item for item in plan["batches"] if item["batch_id"] == batch_id)
    scores: dict[str, int] = {}
    priorities: dict[str, int] = {}
    for block in pending:
        block_id = block["block_id"]
        scores[block_id] = (
            1_000_000 * counts.get(("direction", block["direction"]), 0)
            + 1_000 * counts.get(("duty", block["absolute_duty"]), 0)
            + counts.get(("bridge", block["terminal_bridge_mode"]), 0)
        )
        priorities[block_id] = random_priority(batch["seed"], stratum, block_id)
    selected = min(
        pending,
        key=lambda block: (
            scores[block["block_id"]],
            priorities[block["block_id"]],
            block["block_id"],
        ),
    )
    return {
        "eligible_block_ids": sorted(scores),
        "imbalance_scores": scores,
        "random_priorities": priorities,
        "selected_block_id": selected["block_id"],
        "reason": "minimum-imbalance-then-seed-priority-then-block-id",
    }


def voltage_stratum(plan: dict[str, Any], previous: str, samples: list[float]) -> str:
    """Apply rounded-median hysteresis after exactly the required settled samples."""
    scheduler = plan["voltage_scheduler"]
    _require(
        len(samples) == scheduler["transition_confirmation_samples"],
        "wrong voltage confirmation sample count",
    )
    measured = round(statistics.median(samples), 2)
    thresholds = scheduler["transition_thresholds_v"]
    if previous == "low" and measured >= thresholds["low_to_nominal"]:
        return "nominal"
    if previous == "nominal" and measured <= thresholds["nominal_to_low"]:
        return "low"
    if previous == "nominal" and measured >= thresholds["nominal_to_high"]:
        return "high"
    if previous == "high" and measured <= thresholds["high_to_nominal"]:
        return "nominal"
    return previous


def retry_phase_order(
    plan: dict[str, Any],
    batch_id: str,
    attempt_id: str,
    terminal_statuses: dict[str, str],
) -> list[str]:
    """Order retry phases solely from terminal class and the declared group seed."""
    batch = next(item for item in plan["batches"] if item["batch_id"] == batch_id)
    group_seeds = {item["group_id"]: item["seed"] for item in plan["groups"]}
    status_rank = {"failed": 0, "aborted": 1, "not-started": 2}
    eligible = [
        group
        for group in batch["phase_group_order"]
        if terminal_statuses[group] in status_rank
    ]
    return sorted(
        eligible,
        key=lambda group: (
            status_rank[terminal_statuses[group]],
            hashlib.sha256(
                f"{group_seeds[group]}:{attempt_id}:{group}".encode()
            ).digest(),
            batch["phase_group_order"].index(group),
        ),
    )


def golden_phase_order(
    plan: dict[str, Any], batch_id: str, group_id: str, stratum: str
) -> list[str]:
    """Produce the deterministic balanced order used by the golden schedule fixture."""
    batch = next(item for item in plan["batches"] if item["batch_id"] == batch_id)
    pending = construct_phase_blocks(plan, group_id, batch["phase"])
    counts: dict[tuple[str, Any], int] = {}
    ordered: list[str] = []
    while pending:
        decision = scheduler_decision(plan, batch_id, stratum, pending, counts)
        selected = next(
            block
            for block in pending
            if block["block_id"] == decision["selected_block_id"]
        )
        pending.remove(selected)
        ordered.append(selected["block_id"])
        for dimension, value in (
            ("direction", selected["direction"]),
            ("duty", selected["absolute_duty"]),
            ("bridge", selected["terminal_bridge_mode"]),
        ):
            counts[(dimension, value)] = counts.get((dimension, value), 0) + 1
    return ordered


def validate_manifest(manifest: dict[str, Any], plan: dict[str, Any]) -> None:
    """Require complete phase evidence, provenance, and process separation metadata."""
    _schema_validate(manifest, MANIFEST_SCHEMA_PATH)
    roles = [item["role"] for item in manifest["files"]]
    _require(
        sorted(roles)
        == ["phase-separation-ledger", "raw-telemetry", "scheduler-decisions"],
        "manifest evidence file roles differ",
    )
    _require(
        manifest["identities"]["plan_sha256"] == EXPECTED_PLAN_CONTRACT_SHA256,
        "manifest plan identity differs",
    )
    scheduler_file = next(
        item for item in manifest["files"] if item["role"] == "scheduler-decisions"
    )
    _require(
        (scheduler_file["path"], scheduler_file["sha256"])
        == (
            manifest["scheduler_decision_log"]["path"],
            manifest["scheduler_decision_log"]["sha256"],
        ),
        "scheduler evidence identity differs",
    )
    _require(
        manifest["record_fields"] == plan["required_record_fields"],
        "manifest record provenance differs",
    )
    _require(
        manifest["scheduler_decision_log"]["fields"]
        == plan["voltage_scheduler"]["decision_log_fields"],
        "scheduler decision fields differ",
    )
    if manifest["status"] == "complete":
        separation = manifest["separation_evidence"]
        for name in (
            "safe_disarmed_verified",
            "previous_process_exited",
            "fresh_process_verified",
            "fresh_lease_verified",
            "state_reset_verified",
        ):
            _require(separation[name] is True, f"separation evidence false: {name}")
        batch = next(
            item for item in plan["batches"] if item["batch_id"] == manifest["batch_id"]
        )
        phase_index = batch["phase_group_order"].index(manifest["group_id"])
        _require(manifest["phase_index"] == phase_index, "manifest phase index differs")
        predecessors = (
            separation["previous_manifest_sha256"],
            separation["previous_process_instance_id"],
            separation["previous_lease_generation"],
            separation["previous_log_sha256"],
        )
        if phase_index == 0:
            _require(
                all(value is None for value in predecessors),
                "first phase names predecessor evidence",
            )
        else:
            _require(
                all(value is not None for value in predecessors),
                "later phase lacks predecessor evidence",
            )
            _require(
                separation["previous_process_instance_id"]
                != manifest["identities"]["process_instance_id"],
                "process instance was reused",
            )
            _require(
                separation["previous_lease_generation"]
                != manifest["identities"]["lease_generation"],
                "lease generation was reused",
            )


def validate_manifest_chain(
    manifests: list[dict[str, Any]], plan: dict[str, Any]
) -> None:
    """Verify a complete batch attempt as an unbroken, hash-linked phase chain."""
    _require(bool(manifests), "manifest chain is empty")
    for manifest in manifests:
        validate_manifest(manifest, plan)
    ordered = sorted(manifests, key=lambda item: item["phase_index"])
    _require(
        [item["phase_index"] for item in ordered] == list(range(len(ordered))),
        "manifest chain skips a phase",
    )
    batch_attempt = ordered[0]["batch_attempt_id"]
    batch_id = ordered[0]["batch_id"]
    for previous, current in zip(ordered, ordered[1:]):
        _require(
            current["batch_attempt_id"] == batch_attempt
            and current["batch_id"] == batch_id,
            "manifest chain crosses batch identity",
        )
        separation = current["separation_evidence"]
        previous_raw = next(
            item for item in previous["files"] if item["role"] == "raw-telemetry"
        )
        _require(
            separation["previous_manifest_sha256"] == canonical_sha256(previous),
            "predecessor manifest hash differs",
        )
        _require(
            separation["previous_process_instance_id"]
            == previous["identities"]["process_instance_id"],
            "predecessor process differs",
        )
        _require(
            separation["previous_lease_generation"]
            == previous["identities"]["lease_generation"],
            "predecessor lease differs",
        )
        _require(
            separation["previous_log_sha256"] == previous_raw["sha256"],
            "predecessor log differs",
        )
        _require(
            previous["termination"]
            == {
                "cause": "complete",
                "safe_output_verified": True,
                "lease_revoked": True,
                "process_exited": True,
            },
            "predecessor did not terminate safely",
        )


def _parse_args() -> argparse.Namespace:
    """Parse the hardware-free contract-validation command line."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("plan", "calibration", "physical", "manifest"))
    parser.add_argument("path", nargs="?", type=Path)
    return parser.parse_args()


def main() -> int:
    """Validate one S006 document and return zero only for a complete contract pass."""
    args = _parse_args()
    plan = load_mapping(PLAN_PATH)
    validate_plan(plan)
    if args.kind == "plan":
        if args.path is not None:
            raise ContractError("plan validation does not accept another path")
        return 0
    if args.path is None:
        raise ContractError(f"{args.kind} validation requires a path")
    document = load_mapping(args.path)
    validators = {
        "calibration": validate_calibration_profile,
        "physical": validate_physical_profile,
        "manifest": validate_manifest,
    }
    validators[args.kind](document, plan)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
