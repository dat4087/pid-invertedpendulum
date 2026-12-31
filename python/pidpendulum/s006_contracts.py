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
    "d6df0dec6110c4771be48cb7a3c09e7ae810888186d93f634c171af656592dc3"
)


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
            all(
                _usable_value(measurements[name], {"measured", "derived"})
                for name in names
            ),
            f"complete calibration contains unusable field: {channel}",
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
        statuses = {"measured", "derived"}
    else:
        expected = _effective_parameter_names(plan)
        statuses = {"fitted", "lumped"}
        _require(
            profile["fit_protocol_id"] == plan["fitting_protocol"]["protocol_id"],
            "effective profile has wrong fit protocol",
        )
    _require(set(profile["parameters"]) == expected, "physical profile fields differ")
    _require(
        all(_usable_value(item, statuses) for item in profile["parameters"].values()),
        "complete/candidate physical profile contains unusable field",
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


def golden_phase_order(
    plan: dict[str, Any], batch_id: str, group_id: str, stratum: str
) -> list[str]:
    """Produce the deterministic balanced order used by the golden schedule fixture."""
    batch = next(item for item in plan["batches"] if item["batch_id"] == batch_id)
    pending = construct_phase_blocks(plan, group_id, batch["phase"])
    counts: dict[tuple[str, Any], int] = {}
    ordered: list[str] = []
    while pending:

        def _selection_key(block: dict[str, Any]) -> tuple[int, int, str]:
            """Rank a pending block by balance, frozen hash priority, then ID."""
            score = (
                1_000_000 * counts.get(("direction", block["direction"]), 0)
                + 1_000 * counts.get(("duty", block["absolute_duty"]), 0)
                + counts.get(("bridge", block["terminal_bridge_mode"]), 0)
            )
            return (
                score,
                random_priority(batch["seed"], stratum, block["block_id"]),
                block["block_id"],
            )

        selected = min(pending, key=_selection_key)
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
    roles = {item["role"] for item in manifest["files"]}
    _require(
        roles == {"raw-telemetry", "scheduler-decisions", "phase-separation-ledger"},
        "manifest evidence file roles differ",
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
