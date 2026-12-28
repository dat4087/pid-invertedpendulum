"""Validate the pre-outcome S002 physical-dataset qualification protocol.

JSON Schema protects document shape while this module enforces relationships that
must remain unambiguous across fields: exact horizons, contiguous regime and duty
boundaries, causal provenance, group custody, and frozen S001 identities. It reads
only committed metadata artifacts and never opens physical telemetry.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path, PurePosixPath
from typing import Any

import jsonschema
import yaml

EXPECTED_FROZEN_INPUTS = {
    "config/datasets/existing_results.yaml",
    "config/datasets/source_archive.yaml",
    "config/datasets/source_inventory.yaml",
    "config/schemas/dataset_manifest.schema.json",
    "config/schemas/experiment_run.schema.json",
    "docs/contracts/ROLLOUT_BACKEND_CONTRACT.md",
}
EXPECTED_CAUSAL_INPUTS = {
    "initial_state_history",
    "state_validity_history",
    "motor_action_sequence",
    "bridge_mode_sequence",
    "battery_voltage_sequence",
    "physical_parameters",
}
EXPECTED_TARGETS = {
    "arm_position_rad",
    "pendulum_position_rad",
    "arm_velocity_rad_s",
    "pendulum_velocity_rad_s",
}
EXPECTED_DECISION_STATUSES = {"qualified", "reduced", "failed"}
EXPECTED_SPRINT_DISPOSITIONS = {
    "DatasetQualified",
    "QualifiedForReducedRegimes",
    "DataInsufficient",
}
EXPECTED_PROTOCOL_CANONICAL_SHA256 = (
    "cd50f54f1b7d907e66ccf333783039a735f355771d7db6a62333c0067d057986"
)
EXPECTED_REDUCED_DIMENSIONS = {
    "regime",
    "plant_scope",
    "outputs",
    "horizon",
    "voltage_scope",
    "action_scope",
    "direction_scope",
    "calibration_scope",
    "validation_availability",
}
REDUCED_RAW_TARGETS = {"arm_count_delta", "pendulum_adc_delta"}
ALLOWED_FAILURE_CODES = {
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
}
EXPECTED_PHYSICAL_PARAMETERS = {
    "arm_inertia_kg_m2",
    "pendulum_mass_kg",
    "arm_radius_m",
    "pendulum_com_m",
    "pendulum_length_m",
    "pendulum_pivot_inertia_kg_m2",
    "arm_viscous_friction_n_m_s",
    "pendulum_viscous_friction_n_m_s",
    "pendulum_coulomb_friction_n_m",
    "pendulum_coulomb_smoothing_rad_s",
    "gravity_m_s2",
    "pendulum_coordinate_sign",
    "resistance_ohm",
    "torque_constant_n_m_a",
    "back_emf_v_s_rad",
    "reduction_ratio",
    "driver_resistance_ohm",
    "brake_resistance_ohm",
}


class QualificationProtocolError(ValueError):
    """Typed rejection of an ambiguous or internally inconsistent S002 protocol."""


def load_mapping(path: Path) -> dict[str, Any]:
    """Load one YAML or JSON mapping and reject all other document roots."""
    text = path.read_text(encoding="utf-8")
    value = json.loads(text) if path.suffix == ".json" else yaml.safe_load(text)
    if not isinstance(value, dict):
        raise QualificationProtocolError(f"{path.name} must contain a mapping")
    return value


def sha256_file(path: Path) -> str:
    """Hash exact artifact bytes without applying text normalization."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def canonical_sha256(value: Any) -> str:
    """Return a deterministic identity for a parsed protocol value."""
    encoded = json.dumps(value, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def _finite(value: Any, label: str) -> float:
    """Return one finite non-boolean number or raise a named protocol error."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise QualificationProtocolError(f"{label} must be numeric")
    converted = float(value)
    if not math.isfinite(converted):
        raise QualificationProtocolError(f"{label} must be finite")
    return converted


def _validate_frozen_inputs(protocol: dict[str, Any], root: Path | None) -> None:
    """Require the complete S001 identity set and optionally verify repository bytes."""
    frozen = protocol["s001_boundary"]["frozen_inputs"]
    if set(frozen) != EXPECTED_FROZEN_INPUTS:
        raise QualificationProtocolError("S001 frozen input identity set differs")
    for relative, expected in frozen.items():
        path = PurePosixPath(relative)
        if path.is_absolute() or ".." in path.parts:
            raise QualificationProtocolError(
                "frozen input path is not repository-relative"
            )
        if not isinstance(expected, str) or len(expected) != 64:
            raise QualificationProtocolError("frozen input hash is malformed")
        if root is not None:
            artifact = root.joinpath(*path.parts)
            if not artifact.is_file() or sha256_file(artifact) != expected:
                raise QualificationProtocolError(
                    f"frozen input hash differs: {relative}"
                )


def _validate_horizons(protocol: dict[str, Any]) -> None:
    """Freeze exactly one 5 ms and one 100 ms causal prediction horizon."""
    actual = {
        (
            item["horizon_id"],
            item["interval_count"],
            _finite(item["duration_s"], "duration"),
        )
        for item in protocol["prediction_horizons"]
    }
    expected = {("one-step-5ms", 1, 0.005), ("short-horizon-100ms", 20, 0.1)}
    if actual != expected:
        raise QualificationProtocolError(
            "prediction horizons differ from S002 contract"
        )
    nominal = _finite(protocol["window_rules"]["nominal_period_s"], "nominal period")
    if nominal != 0.005:
        raise QualificationProtocolError("nominal period must be exactly 5 ms")


def _validate_regimes(protocol: dict[str, Any]) -> None:
    """Require deterministic precedence and gap-free upright-error partitions."""
    regimes = protocol["regimes"]
    expected_precedence = [
        "invalid",
        "motor-arm-characterization",
        "balance",
        "capture",
        "swing-up",
    ]
    if regimes.get("annotation_precedence") != expected_precedence:
        raise QualificationProtocolError("annotation precedence differs")
    ordered = [regimes[name] for name in ("balance", "capture", "swing-up")]
    expected_edges = [0.0, math.radians(15.0), math.radians(45.0), math.pi]
    observed = [_finite(ordered[0]["minimum_abs_upright_error_rad"], "regime edge")]
    observed.extend(
        _finite(item["maximum_abs_upright_error_rad"], "regime edge")
        for item in ordered
    )
    if any(
        not math.isclose(a, b, abs_tol=1e-15) for a, b in zip(observed, expected_edges)
    ):
        raise QualificationProtocolError("regime edges differ or contain a gap")
    for left, right in zip(ordered, ordered[1:]):
        if (
            left["maximum_abs_upright_error_rad"]
            != right["minimum_abs_upright_error_rad"]
        ):
            raise QualificationProtocolError("regime edges overlap or contain a gap")
        if left["upper_inclusive"] == right["lower_inclusive"]:
            raise QualificationProtocolError(
                "shared regime edge must belong to one region"
            )


def _validate_action_bins(protocol: dict[str, Any]) -> None:
    """Require the declared zero point and contiguous nonzero absolute-duty bins."""
    bins = protocol["action_coverage"]["absolute_duty_bins"]
    if [item["bin_id"] for item in bins] != [
        "zero",
        "low",
        "medium",
        "high",
        "very-high",
    ]:
        raise QualificationProtocolError("action bin identities or order differ")
    expected = [(0.0, 0.0), (0.0, 0.15), (0.15, 0.35), (0.35, 0.60), (0.60, 1.0)]
    for item, (minimum, maximum) in zip(bins, expected, strict=True):
        if (
            _finite(item["minimum"], "duty minimum") != minimum
            or _finite(item["maximum"], "duty maximum") != maximum
        ):
            raise QualificationProtocolError("action bin edge differs")
    if not bins[0]["lower_inclusive"] or not bins[0]["upper_inclusive"]:
        raise QualificationProtocolError("zero action bin must include zero")
    if bins[1]["lower_inclusive"]:
        raise QualificationProtocolError("low action bin must exclude zero")
    for left, right in zip(bins[1:], bins[2:]):
        if left["maximum"] != right["minimum"]:
            raise QualificationProtocolError("nonzero action bins contain a gap")
        if left["upper_inclusive"] == right["lower_inclusive"]:
            raise QualificationProtocolError(
                "shared action edge must belong to one bin"
            )


def _validate_operational_rules(protocol: dict[str, Any]) -> None:
    """Freeze target, history, annotation, calculation, and split algorithms."""
    if protocol["target_contract"] != {
        "calibrated_si": {
            "representation": "absolute-future-state",
            "equation": "target[k]=state_at_initial_boundary_plus_k_intervals",
            "endpoint_included": True,
            "outputs": [
                "arm_position_rad",
                "pendulum_position_rad",
                "arm_velocity_rad_s",
                "pendulum_velocity_rad_s",
            ],
            "units": ["rad", "rad", "rad/s", "rad/s"],
            "angle_storage": "continuous-unwrapped",
        },
        "uncalibrated_raw": {
            "representation": "raw-coordinate-delta",
            "equation": "target_delta=raw_at_endpoint-raw_at_initial_boundary",
            "endpoint_included": True,
            "outputs": ["arm_count_delta", "pendulum_adc_delta"],
            "units": ["count", "count"],
        },
    }:
        raise QualificationProtocolError("target contract differs")
    if protocol["history_contract"] != {
        "sample_count": 5,
        "sample_period_s": 0.005,
        "includes_initial_boundary": True,
        "ordering": "oldest-to-newest",
        "padding": "forbidden",
        "no_cross": ["source", "related_group", "reset", "invalid_interval"],
    }:
        raise QualificationProtocolError("history contract differs")
    parameters = protocol["physical_parameter_contract"]
    if (
        set(parameters["fields"]) != EXPECTED_PHYSICAL_PARAMETERS
        or parameters["provenance"] != ["measured", "derived"]
        or parameters["bus_voltage_excluded_reason"] != "time-varying sequence input"
    ):
        raise QualificationProtocolError("physical parameter contract differs")
    if set(protocol["calibration_bindings"]) != EXPECTED_TARGETS | {
        "uncalibrated_permitted_targets"
    }:
        raise QualificationProtocolError("state calibration binding set differs")

    windows = protocol["window_rules"]
    exact_window_rules = {
        "stable_selection_order": [
            "related_group_id",
            "source_id",
            "initial_record_index",
            "horizon_interval_count",
        ],
        "regime_assignment": "initial-boundary",
        "regime_crossing": "retain-in-initial-regime-and-label-crossing",
        "invalidity_scope": "history-and-complete-prediction-horizon",
    }
    for name, expected in exact_window_rules.items():
        if windows[name] != expected:
            raise QualificationProtocolError(f"window operational rule differs: {name}")
    if windows["maximum_gap_periods"] != 1:
        raise QualificationProtocolError("maximum gap rule differs")

    action = protocol["action_coverage"]
    if (
        action["minimum_occupied_nonzero_bins_per_sign"] != 3
        or action["minimum_windows_per_required_sign_bin"] != 25
        or action["required_signs"] != ["negative", "positive"]
        or action["full_dynamic_claim_regimes"] != ["swing-up", "capture"]
        or action["direction_definition"] != "sign-of-applied-duty"
        or action["zero_direction_threshold"] != "exact-zero"
    ):
        raise QualificationProtocolError("action coverage rule differs")

    voltage = protocol["voltage_coverage"]
    if (
        voltage["reduced_scope_without_threshold"] != "fixed-or-assumed-voltage"
        or voltage["bin_origin_v"] != 0.0
        or voltage["edge_rule"] != "lower-inclusive-upper-exclusive-except-final"
    ):
        raise QualificationProtocolError("voltage scope or bin rule differs")
    if protocol["calibration"] != {
        "required_for_physical_coordinate_claim": True,
        "reduced_scope_without_identity": "uncalibrated-raw-coordinate-only",
    }:
        raise QualificationProtocolError("calibration rule differs")

    splits = protocol["grouping_and_splits"]
    expected_split_rules = {
        "assignment_seed": 2002,
        "minimum_qualifying_groups_for_validation": 6,
        "minimum_validation_groups": 1,
        "assignment_algorithm": "sha256-seed-plus-group-id-ascending",
        "assignment_algorithm_detail": "score=unsigned-big-endian-sha256(utf8(seed:group_id));sort=(score,group_id);if-count>=6-first-validation-next-development-rest-fit;otherwise-first-development-rest-fit",
        "role_order": ["validation", "development", "fit"],
        "development_groups_when_six_or_more": 1,
        "validation_groups_when_six_or_more": 1,
    }
    for name, expected in expected_split_rules.items():
        if splits[name] != expected:
            raise QualificationProtocolError(f"split rule differs: {name}")

    if protocol["calculation_rules"] != {
        "direction_counts_use": "applied-duty-at-window-initial-boundary",
        "missing_fraction_numerator": "missing-or-invalid-required-samples",
        "missing_fraction_denominator": "scheduled-required-sample-slots",
        "timing_reference": "scheduled-monotonic-release-time",
        "timing_error": "absolute-sample-time-minus-scheduled-time",
        "percentile_method": "nearest-rank",
        "voltage_bin_index": "floor((measured_voltage_v-bin_origin_v)/bin_width_v)",
        "nonoverlapping_window_selection": "greedy-stable-order-earliest-first",
    }:
        raise QualificationProtocolError("calculation rules differ")


def validate_window_candidate(window: dict[str, Any]) -> None:
    """Validate one synthetic or derived window against frozen lineage rules."""
    required = {
        "source_id",
        "source_sha256",
        "related_group_id",
        "plant_scope",
        "initial_record_index",
        "final_record_index",
        "history_record_indices",
        "horizon_interval_count",
        "sample_period_s",
        "crossed_boundaries",
        "all_samples_valid",
        "regime",
        "regime_crossing",
        "input_provenance",
        "target_representation",
        "target_outputs",
        "calibration_scope",
    }
    if not isinstance(window, dict) or set(window) != required:
        raise QualificationProtocolError("window fields differ")
    horizon = window["horizon_interval_count"]
    if horizon not in {1, 20} or (
        window["final_record_index"] - window["initial_record_index"] != horizon
    ):
        raise QualificationProtocolError("window horizon or endpoint differs")
    history = window["history_record_indices"]
    expected_history = list(
        range(window["initial_record_index"] - 4, window["initial_record_index"] + 1)
    )
    if history != expected_history or history[0] < 0:
        raise QualificationProtocolError("window history is incomplete or padded")
    if _finite(window["sample_period_s"], "window sample period") != 0.005:
        raise QualificationProtocolError("window sample period differs")
    if window["crossed_boundaries"] or not window["all_samples_valid"]:
        raise QualificationProtocolError(
            "window crosses a forbidden boundary or invalid sample"
        )
    if window["plant_scope"] not in {
        "pendulum-attached",
        "pendulum-detached",
        "pendulum-restrained",
    }:
        raise QualificationProtocolError("window plant scope differs")
    if window["regime"] not in {
        "motor-arm-characterization",
        "swing-up",
        "capture",
        "balance",
    } or not isinstance(window["regime_crossing"], bool):
        raise QualificationProtocolError("window regime or crossing label differs")
    if window["regime"] == "motor-arm-characterization":
        if window["plant_scope"] not in {"pendulum-detached", "pendulum-restrained"}:
            raise QualificationProtocolError("motor-arm window plant scope differs")
    elif window["plant_scope"] != "pendulum-attached":
        raise QualificationProtocolError("dynamic window requires attached pendulum")
    target_relationships = {
        "calibrated-si": (
            "absolute-future-state",
            EXPECTED_TARGETS,
        ),
        "uncalibrated-raw-coordinate-only": (
            "raw-coordinate-delta",
            REDUCED_RAW_TARGETS,
        ),
    }
    if window["calibration_scope"] not in target_relationships:
        raise QualificationProtocolError("window calibration scope differs")
    representation, permitted_outputs = target_relationships[
        window["calibration_scope"]
    ]
    if (
        window["target_representation"] != representation
        or not window["target_outputs"]
        or not set(window["target_outputs"]).issubset(permitted_outputs)
    ):
        raise QualificationProtocolError("window target representation differs")
    provenance = window["input_provenance"]
    if set(provenance) != EXPECTED_CAUSAL_INPUTS:
        raise QualificationProtocolError("window causal provenance fields differ")
    permitted = {
        "initial_state_history": {"measured", "derived"},
        "state_validity_history": {"measured", "derived"},
        "motor_action_sequence": {"applied"},
        "bridge_mode_sequence": {"applied"},
        "battery_voltage_sequence": {"measured", "assumed"},
        "physical_parameters": {"measured", "derived"},
    }
    if any(provenance[name] not in allowed for name, allowed in permitted.items()):
        raise QualificationProtocolError("window provenance value differs")


def assign_group_roles(
    group_ids: list[str], protocol: dict[str, Any]
) -> list[dict[str, str]]:
    """Apply the exact seeded SHA-256 group ordering and role-count algorithm."""
    if not group_ids or len(group_ids) != len(set(group_ids)):
        raise QualificationProtocolError("group identities must be nonempty and unique")
    seed = protocol["grouping_and_splits"]["assignment_seed"]

    def _key(group_id: str) -> tuple[int, str]:
        encoded = f"{seed}:{group_id}".encode()
        return int.from_bytes(hashlib.sha256(encoded).digest(), "big"), group_id

    ordered = sorted(group_ids, key=_key)
    result = []
    for index, group_id in enumerate(ordered):
        if len(ordered) >= 6 and index == 0:
            role = "validation"
        elif (len(ordered) >= 6 and index == 1) or (len(ordered) < 6 and index == 0):
            role = "development"
        else:
            role = "fit"
        result.append(
            {
                "related_group_id": group_id,
                "role": role,
                "inspection_state": "inspected",
            }
        )
    return result


def validate_group_assignments(assignments: list[dict[str, Any]]) -> None:
    """Reject group leakage and any existing-data holdout assignment."""
    seen: set[str] = set()
    for assignment in assignments:
        if set(assignment) != {"related_group_id", "role", "inspection_state"}:
            raise QualificationProtocolError("group assignment fields differ")
        group = assignment["related_group_id"]
        if group in seen:
            raise QualificationProtocolError("related group appears in multiple roles")
        seen.add(group)
        if assignment["inspection_state"] != "inspected":
            raise QualificationProtocolError("existing group inspection state differs")
        if assignment["role"] not in {
            "fit",
            "development",
            "validation",
            "excluded",
        }:
            raise QualificationProtocolError("existing group role is prohibited")


def validate_coverage_evidence(
    evidence: dict[str, Any], protocol: dict[str, Any]
) -> None:
    """Recalculate measured-voltage coverage instead of trusting an aggregate label."""
    if set(evidence) != {
        "window_count",
        "independent_group_ids",
        "voltage_provenance",
    }:
        raise QualificationProtocolError("coverage evidence fields differ")
    provenance = evidence["voltage_provenance"]
    if evidence["window_count"] != len(provenance):
        raise QualificationProtocolError("coverage window count differs")
    measured = sum(value == "measured" for value in provenance)
    fraction = measured / len(provenance) if provenance else 0.0
    if fraction < protocol["voltage_coverage"]["measured_window_fraction"]:
        raise QualificationProtocolError("measured voltage coverage is insufficient")
    groups = evidence["independent_group_ids"]
    if (
        len(groups) != len(set(groups))
        or len(groups)
        < protocol["quality_thresholds"]["minimum_independent_groups_per_claim"]
    ):
        raise QualificationProtocolError("independent group coverage is insufficient")


def validate_qualification_decision(decision: dict[str, Any]) -> None:
    """Constrain full/reduced/failed decisions to exact machine-readable scope."""
    if set(decision) != EXPECTED_REDUCED_DIMENSIONS | {"status", "failure_codes"}:
        raise QualificationProtocolError("qualification decision dimensions differ")
    if decision["status"] not in EXPECTED_DECISION_STATUSES:
        raise QualificationProtocolError("qualification decision status differs")
    if decision["regime"] not in {
        "motor-arm-characterization",
        "swing-up",
        "capture",
        "balance",
    }:
        raise QualificationProtocolError("qualification regime differs")
    allowed_plant_scopes = {
        "motor-arm-characterization": {"pendulum-detached", "pendulum-restrained"},
        "swing-up": {"pendulum-attached"},
        "capture": {"pendulum-attached"},
        "balance": {"pendulum-attached"},
    }
    if decision["plant_scope"] not in allowed_plant_scopes[decision["regime"]]:
        raise QualificationProtocolError("qualification plant scope differs")
    if decision["horizon"] not in {"one-step-5ms", "short-horizon-100ms"}:
        raise QualificationProtocolError("qualification horizon differs")
    if not decision["outputs"] or not set(decision["outputs"]).issubset(
        EXPECTED_TARGETS | REDUCED_RAW_TARGETS
    ):
        raise QualificationProtocolError("qualification output scope differs")
    allowed_scopes = {
        "voltage_scope": {"measured-variable-voltage", "fixed-or-assumed-voltage"},
        "calibration_scope": {
            "calibrated-si",
            "uncalibrated-raw-coordinate-only",
        },
        "validation_availability": {
            "independent-validation",
            "no-independent-validation",
        },
    }
    for name, allowed in allowed_scopes.items():
        if decision[name] not in allowed:
            raise QualificationProtocolError(f"qualification scope differs: {name}")
    if decision["action_scope"] not in {
        "both-signs-three-nonzero-bins",
        "positive-only-observed-bins",
        "negative-only-observed-bins",
        "zero-only",
    }:
        raise QualificationProtocolError("qualification action scope differs")
    if decision["direction_scope"] not in {
        "negative-and-positive",
        "positive-only",
        "negative-only",
        "none",
    }:
        raise QualificationProtocolError("qualification direction scope differs")
    failures = decision["failure_codes"]
    if len(failures) != len(set(failures)) or not set(failures).issubset(
        ALLOWED_FAILURE_CODES
    ):
        raise QualificationProtocolError("qualification failure code differs")
    if decision["status"] == "qualified":
        if failures or set(decision["outputs"]) != EXPECTED_TARGETS:
            raise QualificationProtocolError(
                "full qualification cannot carry restrictions"
            )
        if (
            decision["voltage_scope"] != "measured-variable-voltage"
            or decision["calibration_scope"] != "calibrated-si"
            or decision["validation_availability"] != "independent-validation"
        ):
            raise QualificationProtocolError("full qualification scope was reduced")
        if (
            decision["action_scope"] != "both-signs-three-nonzero-bins"
            or decision["direction_scope"] != "negative-and-positive"
        ):
            raise QualificationProtocolError(
                "full qualification action scope was reduced"
            )
    elif not failures:
        raise QualificationProtocolError(
            "reduced or failed decision requires failure codes"
        )
    if decision["calibration_scope"] == "uncalibrated-raw-coordinate-only" and not set(
        decision["outputs"]
    ).issubset(REDUCED_RAW_TARGETS):
        raise QualificationProtocolError("uncalibrated decision must use raw targets")
    if decision["calibration_scope"] == "calibrated-si" and not set(
        decision["outputs"]
    ).issubset(EXPECTED_TARGETS):
        raise QualificationProtocolError("calibrated decision must use SI targets")


def validate_protocol(
    protocol: dict[str, Any], schema: dict[str, Any], *, root: Path | None = None
) -> None:
    """Validate schema, identities, causality, custody, thresholds, and exact edges."""
    jsonschema.Draft202012Validator(schema).validate(protocol)
    _validate_frozen_inputs(protocol, root)
    _validate_horizons(protocol)
    _validate_regimes(protocol)
    _validate_action_bins(protocol)
    _validate_operational_rules(protocol)

    semantics = protocol["required_semantics"]
    if set(semantics["causal_inputs"]) != EXPECTED_CAUSAL_INPUTS:
        raise QualificationProtocolError("causal input set differs")
    if set(semantics["targets"]) != EXPECTED_TARGETS:
        raise QualificationProtocolError("prediction target set differs")
    voltage_provenance = semantics["full_claim_input_provenance"].get(
        "battery_voltage_sequence"
    )
    if voltage_provenance != ["measured"]:
        raise QualificationProtocolError("full claim requires measured battery voltage")

    windows = protocol["window_rules"]
    if (
        windows["interpolation_allowed"]
        or windows["overlap_allowed_for_coverage_counts"]
    ):
        raise QualificationProtocolError(
            "qualification windows cannot interpolate or overlap"
        )
    if set(windows["no_cross"]) != {
        "source",
        "related_group",
        "reset",
        "invalid_interval",
    }:
        raise QualificationProtocolError("window no-cross boundary set differs")

    quality = protocol["quality_thresholds"]
    expected_quality = {
        "maximum_missing_required_fraction_per_group": 0.01,
        "maximum_p99_absolute_timing_error_s": 0.0005,
        "minimum_independent_groups_per_claim": 5.0,
        "minimum_nonoverlapping_windows_per_regime_horizon": 100.0,
        "minimum_groups_per_required_direction": 2.0,
    }
    for name, expected in expected_quality.items():
        if _finite(quality[name], name) != expected:
            raise QualificationProtocolError(f"quality threshold differs: {name}")

    voltage = protocol["voltage_coverage"]
    if (
        _finite(voltage["measured_window_fraction"], "measured voltage fraction")
        != 0.90
        or _finite(voltage["bin_width_v"], "voltage bin width") != 0.5
        or voltage["minimum_occupied_bins"] != 3
    ):
        raise QualificationProtocolError("voltage coverage threshold differs")

    splits = protocol["grouping_and_splits"]
    if splits["indivisible_unit"] != "related_acquisition_group":
        raise QualificationProtocolError(
            "split unit must be the related acquisition group"
        )
    if splits["existing_inspection_state"] != "inspected":
        raise QualificationProtocolError("existing data must remain inspected")
    if (
        "holdout" not in splits["prohibited_existing_roles"]
        or "holdout" in splits["permitted_existing_roles"]
    ):
        raise QualificationProtocolError("existing data cannot be assigned holdout")

    decisions = protocol["decisions"]
    if set(decisions["statuses"]) != EXPECTED_DECISION_STATUSES:
        raise QualificationProtocolError("qualification decision statuses differ")
    if set(decisions["sprint_dispositions"]) != EXPECTED_SPRINT_DISPOSITIONS:
        raise QualificationProtocolError("sprint dispositions differ")
    if set(decisions["reduced_claim_dimensions"]) != EXPECTED_REDUCED_DIMENSIONS:
        raise QualificationProtocolError("reduced claim dimensions differ")
    if set(decisions["failure_codes"]) != ALLOWED_FAILURE_CODES:
        raise QualificationProtocolError("failure code vocabulary differs")
    if canonical_sha256(protocol) != EXPECTED_PROTOCOL_CANONICAL_SHA256:
        raise QualificationProtocolError(
            "protocol content identity differs; create a reviewed revision"
        )


def main(argv: list[str] | None = None) -> int:
    """Validate the committed protocol and print its canonical reviewed identity."""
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
    parser.add_argument("--root", type=Path, default=Path.cwd())
    arguments = parser.parse_args(argv)
    protocol = load_mapping(arguments.protocol)
    schema = load_mapping(arguments.schema)
    validate_protocol(protocol, schema, root=arguments.root.resolve())
    print(
        f"protocol={protocol['protocol_id']} canonical_sha256={canonical_sha256(protocol)}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
