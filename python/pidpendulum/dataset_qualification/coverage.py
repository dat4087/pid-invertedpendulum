"""Apply the frozen S002 protocol to the immutable WS03 audit artifact.

The analyzer consumes only committed protocol and WS03-derived metadata. It never
opens physical telemetry, changes annotations, or invents unavailable provenance.
Every decision carries arithmetic evidence and an exact protocol-valid scope tuple.
"""

from __future__ import annotations

import argparse
import collections
import hashlib
from pathlib import Path
from typing import Any

import yaml

from pidpendulum.dataset_qualification.annotate import decode_window_block
from pidpendulum.dataset_qualification.protocol import (
    EXPECTED_PROTOCOL_CANONICAL_SHA256,
    assign_group_roles,
    canonical_sha256,
    load_mapping,
    validate_group_assignments,
    validate_protocol,
    validate_qualification_decision,
)

SI_OUTPUTS = (
    "arm_position_rad",
    "pendulum_position_rad",
    "arm_velocity_rad_s",
    "pendulum_velocity_rad_s",
)
RAW_OUTPUTS = ("arm_count_delta", "pendulum_adc_delta")
CLAIM_SCOPES = (
    ("motor-arm-characterization", "pendulum-detached"),
    ("motor-arm-characterization", "pendulum-restrained"),
    ("swing-up", "pendulum-attached"),
    ("capture", "pendulum-attached"),
    ("balance", "pendulum-attached"),
)
HORIZONS = ("one-step-5ms", "short-horizon-100ms")
FAILURE_ORDER = (
    "missing-causal-input",
    "insufficient-groups",
    "insufficient-windows",
    "missing-direction",
    "missing-action-coverage",
    "voltage-provenance",
    "voltage-coverage",
    "calibration-absent",
    "timing-quality",
    "missingness",
    "no-independent-validation",
    "unsupported-reader",
    "invalid-lineage",
)


class CoverageError(ValueError):
    """Reject an incompatible, broadened, or internally inconsistent WS04 input."""


def sha256_file(path: Path) -> str:
    """Return the exact byte identity of one WS04 input artifact."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _new_observation() -> dict[str, Any]:
    """Create mutable counters for one regime/scope/horizon evidence slice."""
    return {
        "window_count": 0,
        "group_window_counts": collections.Counter(),
        "direction_window_counts": collections.Counter(),
        "direction_groups": collections.defaultdict(set),
        "sign_bin_window_counts": collections.Counter(),
        "voltage_sequence_provenance_counts": collections.Counter(),
        "initial_voltage_bins": collections.Counter(),
        "parameter_provenance_counts": collections.Counter(),
    }


def collect_observations(audit: dict[str, Any]) -> dict[tuple[str, str, str], dict]:
    """Decode every WS03 window once and aggregate only frozen decision dimensions."""
    observations: dict[tuple[str, str, str], dict] = collections.defaultdict(
        _new_observation
    )
    for source in audit["sources"]:
        group_id = source["related_group_id"]
        for horizon, block in source["window_series"].items():
            for window in decode_window_block(block):
                annotation = window["annotation_key"]
                if len(annotation) != len(audit["annotation_key_fields"]):
                    raise CoverageError("window annotation width differs")
                values = dict(
                    zip(audit["annotation_key_fields"], annotation, strict=True)
                )
                key = (
                    values["initial_regime"],
                    values["plant_scope"],
                    horizon,
                )
                observed = observations[key]
                observed["window_count"] += 1
                observed["group_window_counts"][group_id] += 1
                direction = values["applied_duty_direction"]
                duty_bin = values["absolute_applied_duty_bin"]
                observed["direction_window_counts"][direction] += 1
                observed["direction_groups"][direction].add(group_id)
                observed["sign_bin_window_counts"][(direction, duty_bin)] += 1
                voltage = values["battery_voltage_sequence_provenance"]
                observed["voltage_sequence_provenance_counts"][voltage] += 1
                if values["measured_battery_voltage_half_volt_bin"] != "unavailable":
                    observed["initial_voltage_bins"][
                        values["measured_battery_voltage_half_volt_bin"]
                    ] += 1
                observed["parameter_provenance_counts"][
                    values["physical_parameter_provenance"]
                ] += 1
    return observations


def _gate(actual: Any, threshold: Any, passed: bool, **details: Any) -> dict[str, Any]:
    """Build one explicit arithmetic gate without hiding unavailable evidence."""
    return {"actual": actual, "threshold": threshold, "passed": passed, **details}


def _action_scope(observed: dict[str, Any], dynamic: bool) -> tuple[str, str]:
    """Return the evaluated action and direction claim scopes.

    Dynamic regimes evaluate the frozen full both-sign/three-bin claim even when it
    fails; the accompanying gate records observed bins. Other regimes report the
    strongest direction subset directly visible in their candidate windows.
    """
    directions = {
        name
        for name in ("negative", "positive")
        if observed["direction_window_counts"][name]
    }
    if dynamic:
        return "both-signs-three-nonzero-bins", "negative-and-positive"
    if directions == {"negative", "positive"}:
        return "both-signs-three-nonzero-bins", "negative-and-positive"
    if directions == {"positive"}:
        return "positive-only-observed-bins", "positive-only"
    if directions == {"negative"}:
        return "negative-only-observed-bins", "negative-only"
    return "zero-only", "none"


def _decision_evidence(
    observed: dict[str, Any],
    protocol: dict[str, Any],
    group_timing: dict[str, int | None],
    group_missingness: dict[str, dict[str, Any]],
    missingness_contract: str,
    group_roles: dict[str, str],
    dynamic: bool,
) -> tuple[dict[str, Any], list[str]]:
    """Calculate all gates for one claim slice and return ordered failure codes."""
    quality = protocol["quality_thresholds"]
    groups = sorted(observed["group_window_counts"])
    windows = observed["window_count"]
    evidence: dict[str, Any] = {}
    failures: set[str] = set()

    groups_pass = len(groups) >= quality["minimum_independent_groups_per_claim"]
    evidence["independent_groups"] = _gate(
        len(groups),
        quality["minimum_independent_groups_per_claim"],
        groups_pass,
        group_ids=groups,
    )
    if not groups_pass:
        failures.add("insufficient-groups")

    windows_pass = (
        windows >= quality["minimum_nonoverlapping_windows_per_regime_horizon"]
    )
    evidence["nonoverlapping_windows"] = _gate(
        windows,
        quality["minimum_nonoverlapping_windows_per_regime_horizon"],
        windows_pass,
        counts_by_group=dict(sorted(observed["group_window_counts"].items())),
    )
    if not windows_pass:
        failures.add("insufficient-windows")

    direction_actual = {
        sign: len(observed["direction_groups"][sign])
        for sign in ("negative", "positive")
    }
    direction_pass = all(
        count >= quality["minimum_groups_per_required_direction"]
        for count in direction_actual.values()
    )
    evidence["direction_groups"] = _gate(
        direction_actual,
        quality["minimum_groups_per_required_direction"],
        direction_pass,
        group_ids_by_direction={
            sign: sorted(observed["direction_groups"][sign])
            for sign in ("negative", "positive")
        },
    )
    if not direction_pass:
        failures.add("missing-direction")

    sign_bin_counts = {
        f"{sign}:{duty_bin}": observed["sign_bin_window_counts"][(sign, duty_bin)]
        for sign in ("negative", "positive")
        for duty_bin in ("low", "medium", "high", "very-high")
    }
    occupied = {
        sign: sum(
            sign_bin_counts[f"{sign}:{duty_bin}"]
            >= protocol["action_coverage"]["minimum_windows_per_required_sign_bin"]
            for duty_bin in ("low", "medium", "high", "very-high")
        )
        for sign in ("negative", "positive")
    }
    action_pass = (not dynamic) or all(
        value >= protocol["action_coverage"]["minimum_occupied_nonzero_bins_per_sign"]
        for value in occupied.values()
    )
    evidence["action_coverage"] = _gate(
        occupied,
        {
            "minimum_occupied_nonzero_bins_per_sign": protocol["action_coverage"][
                "minimum_occupied_nonzero_bins_per_sign"
            ],
            "minimum_windows_per_sign_bin": protocol["action_coverage"][
                "minimum_windows_per_required_sign_bin"
            ],
        },
        action_pass,
        window_counts_by_sign_bin=sign_bin_counts,
        required_for_regime=dynamic,
    )
    if not action_pass:
        failures.add("missing-action-coverage")

    measured_sequences = observed["voltage_sequence_provenance_counts"]["measured"]
    measured_fraction = measured_sequences / windows if windows else 0.0
    voltage_provenance_pass = (
        measured_fraction >= protocol["voltage_coverage"]["measured_window_fraction"]
    )
    evidence["measured_voltage_sequence_fraction"] = _gate(
        measured_fraction,
        protocol["voltage_coverage"]["measured_window_fraction"],
        voltage_provenance_pass,
        provenance_counts=dict(
            sorted(observed["voltage_sequence_provenance_counts"].items())
        ),
    )
    if not voltage_provenance_pass:
        failures.add("voltage-provenance")
    occupied_voltage_bins = sorted(observed["initial_voltage_bins"])
    voltage_bins_pass = (
        len(occupied_voltage_bins)
        >= protocol["voltage_coverage"]["minimum_occupied_bins"]
    )
    evidence["initial_voltage_bins"] = _gate(
        len(occupied_voltage_bins),
        protocol["voltage_coverage"]["minimum_occupied_bins"],
        voltage_bins_pass,
        occupied_half_volt_bin_indices=occupied_voltage_bins,
    )
    if not voltage_bins_pass:
        failures.add("voltage-coverage")

    timing_values = {group: group_timing.get(group) for group in groups}
    timing_threshold_ns = int(
        quality["maximum_p99_absolute_timing_error_s"] * 1_000_000_000
    )
    failing_timing = sorted(
        group
        for group, value in timing_values.items()
        if value is None or value > timing_threshold_ns
    )
    evidence["group_p99_timing_error_ns"] = _gate(
        max((value or 0 for value in timing_values.values()), default=None),
        timing_threshold_ns,
        bool(groups) and not failing_timing,
        values_by_group=timing_values,
        failing_group_ids=failing_timing,
        percentile_method="nearest-rank",
    )
    if not groups or failing_timing:
        failures.add("timing-quality")

    missingness_values = {
        group: group_missingness[group][missingness_contract]["missing_fraction"]
        for group in groups
        if group in group_missingness
    }
    missingness_available = len(missingness_values) == len(groups) and bool(groups)
    failing_missingness = sorted(
        group
        for group, fraction in missingness_values.items()
        if fraction is None
        or fraction > quality["maximum_missing_required_fraction_per_group"]
    )
    missingness_pass = missingness_available and not failing_missingness
    evidence["maximum_missing_required_fraction_per_group"] = _gate(
        max(
            (value for value in missingness_values.values() if value is not None),
            default=None,
        ),
        quality["maximum_missing_required_fraction_per_group"],
        missingness_pass,
        contract=missingness_contract,
        values_by_group=missingness_values,
        failing_group_ids=failing_missingness,
    )
    if not missingness_pass:
        failures.add("missingness")

    parameter_available = windows > 0 and set(
        observed["parameter_provenance_counts"]
    ).issubset({"measured", "derived"})
    evidence["physical_parameter_binding"] = _gate(
        parameter_available,
        True,
        parameter_available,
        provenance_counts=dict(sorted(observed["parameter_provenance_counts"].items())),
    )
    if not parameter_available:
        failures.add("missing-causal-input")

    validation_groups = sorted(
        group for group in groups if group_roles.get(group) == "validation"
    )
    validation_pass = bool(validation_groups)
    evidence["independent_validation"] = _gate(
        len(validation_groups), 1, validation_pass, group_ids=validation_groups
    )
    if not validation_pass:
        failures.add("no-independent-validation")

    return evidence, [code for code in FAILURE_ORDER if code in failures]


def build_summary(audit: dict[str, Any], protocol: dict[str, Any]) -> dict[str, Any]:
    """Build all exact decisions, arithmetic evidence, and leakage-safe group roles."""
    if audit.get("protocol_canonical_sha256") != EXPECTED_PROTOCOL_CANONICAL_SHA256:
        raise CoverageError("WS03 artifact protocol identity differs")
    if audit.get("source_count") != 401 or audit.get("related_group_count") != 23:
        raise CoverageError("WS03 frozen source boundary differs")
    observations = collect_observations(audit)
    eligible_groups = sorted(
        {
            group
            for observed in observations.values()
            for group in observed["group_window_counts"]
        }
    )
    assignments = assign_group_roles(eligible_groups, protocol)
    assigned_ids = {item["related_group_id"] for item in assignments}
    all_groups = sorted({source["related_group_id"] for source in audit["sources"]})
    assignments.extend(
        {
            "related_group_id": group,
            "role": "excluded",
            "inspection_state": "inspected",
        }
        for group in all_groups
        if group not in assigned_ids
    )
    assignments.sort(key=lambda item: item["related_group_id"])
    validate_group_assignments(assignments)
    role_by_group = {item["related_group_id"]: item["role"] for item in assignments}
    timing = {
        item["related_group_id"]: item[
            "p99_absolute_sample_release_error_ns_nearest_rank"
        ]
        for item in audit["related_group_timing"]
    }
    missingness = {
        item["related_group_id"]: item["contracts"]
        for item in audit["related_group_missingness"]
    }

    decisions = []
    for regime, plant_scope in CLAIM_SCOPES:
        for horizon in HORIZONS:
            observed = observations[(regime, plant_scope, horizon)]
            action_scope, direction_scope = _action_scope(
                observed,
                regime in protocol["action_coverage"]["full_dynamic_claim_regimes"],
            )
            for output in (*SI_OUTPUTS, *RAW_OUTPUTS):
                calibrated = output in SI_OUTPUTS
                calibration_scope = (
                    "calibrated-si"
                    if calibrated
                    else "uncalibrated-raw-coordinate-only"
                )
                evidence, base_failures = _decision_evidence(
                    observed,
                    protocol,
                    timing,
                    missingness,
                    calibration_scope,
                    role_by_group,
                    regime in protocol["action_coverage"]["full_dynamic_claim_regimes"],
                )
                failures = set(base_failures)
                if calibrated or output in RAW_OUTPUTS:
                    # All S001 sources lack calibration identity. Raw outputs name
                    # the permitted reduced scope; SI outputs fail outright.
                    failures.add("calibration-absent")
                ordered_failures = [code for code in FAILURE_ORDER if code in failures]
                decision = {
                    "status": "failed",
                    "failure_codes": ordered_failures,
                    "regime": regime,
                    "plant_scope": plant_scope,
                    "outputs": [output],
                    "horizon": horizon,
                    "voltage_scope": (
                        "measured-variable-voltage"
                        if evidence["measured_voltage_sequence_fraction"]["passed"]
                        and evidence["initial_voltage_bins"]["passed"]
                        else "fixed-or-assumed-voltage"
                    ),
                    "action_scope": action_scope,
                    "direction_scope": direction_scope,
                    "calibration_scope": calibration_scope,
                    "validation_availability": (
                        "independent-validation"
                        if evidence["independent_validation"]["passed"]
                        else "no-independent-validation"
                    ),
                }
                validate_qualification_decision(decision)
                decisions.append({"decision": decision, "evidence": evidence})

    return {
        "schema_version": 2,
        "summary_id": "s002-physical-dataset-qualification-summary-v2",
        "status": "candidate",
        "protocol_canonical_sha256": EXPECTED_PROTOCOL_CANONICAL_SHA256,
        "audit_dataset_id": audit["dataset_id"],
        "source_count": audit["source_count"],
        "related_group_count": audit["related_group_count"],
        "existing_data_inspection_state": "inspected",
        "untouched_holdout_present": False,
        "group_assignments": assignments,
        "decision_count": len(decisions),
        "decisions": decisions,
        "restricted_passing_tuples": [],
        "ws04_result": "no-qualified-or-reduced-tuples",
        "nonclaims": [
            "window volume does not establish independent excitation or identifiability",
            "no existing inspected group is an untouched holdout",
            "this result does not evaluate neural residual improvement",
        ],
    }


def generate_summary(
    protocol_path: Path, schema_path: Path, audit_path: Path
) -> dict[str, Any]:
    """Validate immutable inputs and return the deterministic WS04 summary."""
    protocol = load_mapping(protocol_path)
    validate_protocol(protocol, load_mapping(schema_path), root=Path.cwd())
    audit = load_mapping(audit_path)
    summary = build_summary(audit, protocol)
    summary["input_sha256"] = {
        "protocol": sha256_file(protocol_path),
        "audit": sha256_file(audit_path),
    }
    return summary


def main(argv: list[str] | None = None) -> int:
    """Parse paths, calculate WS04 decisions, and write deterministic YAML."""
    parser = argparse.ArgumentParser(description=__doc__)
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
        "--audit",
        type=Path,
        default=Path("config/datasets/s002_annotated_windows.yaml"),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("config/datasets/s002_qualification_summary.yaml"),
    )
    args = parser.parse_args(argv)
    summary = generate_summary(args.protocol, args.schema, args.audit)
    args.output.write_text(
        yaml.safe_dump(summary, sort_keys=False, allow_unicode=False), encoding="utf-8"
    )
    print(
        f"decisions={summary['decision_count']} "
        f"result={summary['ws04_result']} sha256={canonical_sha256(summary)}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
