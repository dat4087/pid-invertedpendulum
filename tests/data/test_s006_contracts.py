"""Protect the frozen S006 calibration, acquisition, custody, and fit contracts.

These tests intentionally validate scientific meaning in addition to JSON Schema.
Schema validation catches document-shape mistakes; the explicit assertions below
prevent individually valid fields from being combined into a weaker experiment.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
from pathlib import Path

import jsonschema
import pytest
import yaml
from pidpendulum.s006_contracts import (
    EXPECTED_PLAN_CONTRACT_SHA256,
    ContractError,
    a00_randomized_order,
    canonical_sha256,
    construct_phase_blocks,
    golden_phase_order,
    profile_content_sha256,
    retry_phase_order,
    scheduler_decision,
    validate_calibration_profile,
    validate_manifest,
    validate_manifest_chain,
    validate_physical_profile,
    validate_plan,
    voltage_stratum,
)

ROOT = Path(__file__).parents[2]
PLAN_PATH = ROOT / "config/experiments/s006_a00_a10.yaml"
PLAN_SCHEMA_PATH = ROOT / "config/schemas/s006_acquisition_plan.schema.json"
CALIBRATION_SCHEMA_PATH = ROOT / "config/schemas/s006_calibration_profile.schema.json"
PHYSICAL_SCHEMA_PATH = (
    ROOT / "config/schemas/s006_physical_parameter_profile.schema.json"
)
MANIFEST_SCHEMA_PATH = ROOT / "config/schemas/s006_acquisition_manifest.schema.json"

PROTOCOL_PHYSICAL_FIELDS = {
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


def _load_yaml(path: Path) -> dict:
    """Load a mapping and fail clearly if a contract becomes another YAML type."""
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    assert isinstance(document, dict)
    return document


def _load_schema(path: Path) -> dict:
    """Load a Draft 2020-12 schema used by the S006 contract fixtures."""
    return json.loads(path.read_text(encoding="utf-8"))


def _sha256(path: Path) -> str:
    """Return the content identity used to bind S006 to reviewed S002 inputs."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _validate(path: Path, instance: dict) -> None:
    """Validate one in-memory document against an S006 schema path."""
    jsonschema.Draft202012Validator(_load_schema(path)).validate(instance)


def _measurement(
    status: str = "measured",
    value: float | list | None = 1.0,
    units: str = "count",
    method: str = "s006-a00-retained-observation-v1",
    provenance: str = "results/s002-acquisition/a00/raw.yaml",
) -> dict:
    """Build a minimal provenance-rich measurement for schema mutation tests."""
    return {
        "status": status,
        "value": value,
        "units": units,
        "method": method,
        "provenance": provenance,
        "uncertainty": 0.1 if value is not None else None,
        "hardware_unit_id": "blue-unit-01",
    }


def _profile_is_gate_complete(profile: dict, required: set[str]) -> bool:
    """Apply the A00 gate: schema-valid unavailable fields never count as complete."""
    parameters = profile["parameters"]
    return required == set(parameters) and all(
        parameters[name]["status"] in {"measured", "derived"}
        and parameters[name]["value"] is not None
        for name in required
    )


def _select_candidate(candidates: list[dict]) -> str:
    """Implement the frozen scheduler tie-break for deterministic contract tests."""
    return min(
        candidates,
        key=lambda item: (
            item["imbalance_score"],
            item["random_priority"],
            item["block_id"],
        ),
    )["block_id"]


def _retry_membership(phases: list[dict]) -> list[str]:
    """Derive retry membership solely from terminal status, never trajectory data."""
    retry_statuses = {"failed", "aborted", "not-started"}
    return [phase["phase_id"] for phase in phases if phase["status"] in retry_statuses]


def _required_provenance_valid(fields: dict) -> bool:
    """Require voltage to remain measured and motor commands to remain applied."""
    return (
        "battery_voltage_v" in fields["measured"]
        and "applied_duty" in fields["applied"]
        and "applied_bridge" in fields["applied"]
        and "battery_voltage_v" not in fields["derived"]
    )


@pytest.mark.parametrize(
    "schema_path",
    [
        PLAN_SCHEMA_PATH,
        CALIBRATION_SCHEMA_PATH,
        PHYSICAL_SCHEMA_PATH,
        MANIFEST_SCHEMA_PATH,
    ],
)
def test_s006_schemas_are_valid_draft_2020_12_documents(schema_path: Path):
    """Catch malformed schema keywords before an apparently passing validation run."""
    jsonschema.Draft202012Validator.check_schema(_load_schema(schema_path))


def test_plan_validates_and_binds_exact_reviewed_s002_inputs():
    """Reject contract drift away from the independently reviewed S002 evidence."""
    plan = _load_yaml(PLAN_PATH)
    _validate(PLAN_SCHEMA_PATH, plan)
    validate_plan(plan)
    assert plan["inputs"] == {
        "s002_gap_matrix_sha256": _sha256(
            ROOT / "config/experiments/s002_data_gap_matrix.yaml"
        ),
        "s002_protocol_sha256": _sha256(
            ROOT / "config/datasets/s002_qualification_protocol.yaml"
        ),
        "s002_final_review_sha256": _sha256(ROOT / "docs/reviews/S002-final-review.md"),
        "runtime_envelope_sha256": _sha256(
            ROOT / "config/runtime/blue_powered_hybrid_effective_v2.yaml"
        ),
        "prior_characterization_envelope_sha256": _sha256(
            ROOT / "config/motor_system_id/detached_arm_steady_decay.yaml"
        ),
        "characterization_runtime_sha256": _sha256(
            ROOT / "hardware/beaglebone_blue/runtime/src/characterization_main.cpp"
        ),
    }
    assert plan["planning_only"] is True
    assert plan["hardware_execution_authorized"] is False


def test_plan_schema_rejects_identity_and_authority_substitution():
    """Prevent a valid-looking plan from granting hardware power or changing identity."""
    plan = _load_yaml(PLAN_PATH)
    for key, value in (
        ("plan_id", "replacement-plan"),
        ("planning_only", False),
        ("hardware_execution_authorized", True),
    ):
        mutation = copy.deepcopy(plan)
        mutation[key] = value
        with pytest.raises(jsonschema.ValidationError):
            _validate(PLAN_SCHEMA_PATH, mutation)


@pytest.mark.parametrize(
    "mutation",
    [
        lambda plan: plan["fitting_protocol"]["adequacy_metrics"].update(
            one_step_arm_velocity_rmse_rad_s_maximum=999999
        ),
        lambda plan: plan["fitting_protocol"]["preprocessing"][
            "fit_groups_only"
        ].append("s002-motor-development-01"),
        lambda plan: plan["required_record_fields"]["measured"].remove(
            "battery_voltage_v"
        ),
        lambda plan: plan["phase_boundary"].update(revoke_lease=False),
        lambda plan: plan["voltage_scheduler"]["transition_thresholds_v"].update(
            high_to_nominal=6.0
        ),
    ],
)
def test_semantic_validator_rejects_consequential_plan_substitutions(mutation):
    """Close every schema-valid plan attack demonstrated by the WS02 review."""
    plan = _load_yaml(PLAN_PATH)
    mutation(plan)
    with pytest.raises(ContractError, match="contract identity mismatch"):
        validate_plan(plan)


def test_six_groups_have_frozen_unique_roles_seeds_and_counterbalanced_orders():
    """Protect five fit plus one development group from leakage or time-order bias."""
    plan = _load_yaml(PLAN_PATH)
    groups = plan["groups"]
    assert len({group["group_id"] for group in groups}) == 6
    assert len({group["seed"] for group in groups}) == 6
    assert [group["split_role"] for group in groups].count("fit") == 5
    assert [group["split_role"] for group in groups].count("development") == 1
    detached, restrained = plan["batches"]
    assert set(detached["phase_group_order"]) == {group["group_id"] for group in groups}
    assert restrained["phase_group_order"] == list(
        reversed(detached["phase_group_order"])
    )


def test_phase_boundary_requires_complete_process_and_state_separation():
    """Ensure automation does not turn one continuous run into six fake groups."""
    boundary = _load_yaml(PLAN_PATH)["phase_boundary"]
    assert boundary["zero_output_minimum_s"] == 10.0
    assert boundary["settled_window_s"] == 2.0
    assert boundary["maximum_abs_arm_rate_rad_s"] == 0.05
    required_true = {
        "finalize_and_hash_log",
        "revoke_lease",
        "verify_safe_disarmed_output",
        "exit_native_process",
        "require_fresh_process_instance",
        "require_fresh_lease_generation",
        "reset_estimator_and_controller",
        "require_new_manifest_and_log",
    }
    assert all(boundary[name] is True for name in required_true)
    assert boundary["boundary_failure_action"] == "abort-batch"


def test_action_count_meets_short_horizon_coverage_within_batch_deadline():
    """Prevent a coverage recipe that is either too sparse or impossible to finish."""
    plan = _load_yaml(PLAN_PATH)
    design = plan["action_design"]
    groups_per_batch = len(plan["groups"])
    repeats = design["repetitions_per_group_combination"]
    terminal_modes = len(design["terminal_bridge_modes"])
    # The shortest 125 ms pulse supplies one nonoverlapping 100 ms window. It is
    # therefore limits the aggregate campaign-level >=25-window sign/duty coverage
    # criterion. This is distinct from the eight-window development-cell gate.
    minimum_short_horizon_windows = groups_per_batch * repeats * terminal_modes
    assert minimum_short_horizon_windows >= 25
    block_count = (
        groups_per_batch
        * repeats
        * len(design["applied_duty_fractions"])
        * len(design["directions"])
        * terminal_modes
    )
    average_drive_s = sum(
        design["drive_duration_ms_by_abs_duty"][f"{duty:.2f}"] / 1000.0
        for duty in design["applied_duty_fractions"]
    ) / len(design["applied_duty_fractions"])
    nominal_duration_s = (
        block_count
        * (
            average_drive_s
            + design["terminal_duration_ms"] / 1000.0
            + design["block_pause_s"]
        )
        + groups_per_batch * plan["phase_boundary"]["zero_output_minimum_s"]
    )
    assert nominal_duration_s < plan["maximum_duration_s"]


def test_safety_envelope_is_exact_hash_bound_and_cannot_restart_after_fault():
    """Keep automated batches inside reviewed native limits without hidden defaults."""
    plan = _load_yaml(PLAN_PATH)
    safety = plan["safety_contract"]
    assert safety == {
        "fault_bridge_mode": "standby",
        "maximum_abs_arm_rate_rad_s": 70.0,
        "maximum_abs_pendulum_rate_rad_s": 35.0,
        "minimum_battery_voltage_v": 7.0,
        "maximum_battery_voltage_v": 8.49,
        "maximum_abs_duty": 0.70,
        "lease_duration_s": 0.5,
        "lease_renewal_period_s": 0.1,
        "deadline_tolerance_s": 0.1,
        "batch_deadline_s": 2700,
        "automatic_restart_after_fault": False,
        "acknowledgement_required": (
            "i-confirm-attended-connected-test-without-independent-watchdog"
        ),
        "sources": [
            "config/runtime/blue_powered_hybrid_effective_v2.yaml",
            "config/motor_system_id/detached_arm_steady_decay.yaml",
            "hardware/beaglebone_blue/runtime/src/characterization_main.cpp",
        ],
    }


def test_voltage_scheduler_freezes_measurement_hysteresis_and_safe_exhaustion():
    """Keep discharge and bin-boundary behavior deterministic and scientifically visible."""
    scheduler = _load_yaml(PLAN_PATH)["voltage_scheduler"]
    assert scheduler["selection_measurement"] == (
        "median-final-200-valid-zero-output-samples"
    )
    assert scheduler["measurement_rounding_v"] == 0.01
    assert scheduler["transition_hysteresis_v"] == 0.05
    assert scheduler["transition_thresholds_v"] == {
        "low_to_nominal": 7.55,
        "nominal_to_low": 7.45,
        "nominal_to_high": 8.05,
        "high_to_nominal": 7.95,
    }
    assert scheduler["transition_confirmation_samples"] == 200
    assert scheduler["imbalance_score"] == (
        "1000000*current_stratum_direction_count+"
        "1000*current_stratum_absolute_duty_count+"
        "current_stratum_terminal_bridge_count"
    )
    assert scheduler["random_priority_derivation"] == (
        "unsigned-big-endian-sha256(utf8(batch_seed:current_stratum:block_id))"
    )
    assert scheduler["analysis_uses_scheduler_label"] is False
    assert scheduler["no_eligible_block_action"] == "coverage_pending"
    assert scheduler["discharge_only_waiting"] == "forbidden"
    assert scheduler["cross_stratum_substitution"] == "forbidden"

    candidates = [
        {"block_id": "b", "imbalance_score": 1, "random_priority": 20},
        {"block_id": "a", "imbalance_score": 1, "random_priority": 10},
        {"block_id": "c", "imbalance_score": 2, "random_priority": 0},
    ]
    assert _select_candidate(candidates) == "a"
    priority_mutation = copy.deepcopy(candidates)
    priority_mutation[0]["random_priority"] = 0
    assert _select_candidate(priority_mutation) == "b"


def test_retry_membership_uses_status_not_outcome_and_preserves_completed_phases():
    """Prevent favorable-attempt selection after an automated batch interruption."""
    phases = [
        {"phase_id": "p1", "status": "complete", "rmse": 100.0},
        {"phase_id": "p2", "status": "failed", "rmse": 0.0},
        {"phase_id": "p3", "status": "not-started", "rmse": None},
    ]
    assert _retry_membership(phases) == ["p2", "p3"]
    phases[0]["rmse"] = 0.0
    phases[1]["rmse"] = 100.0
    assert _retry_membership(phases) == ["p2", "p3"]
    retry = _load_yaml(PLAN_PATH)["retry_contract"]
    assert retry["trajectory_outcome_access_before_retry_plan"] == "forbidden"


def test_a00_required_fields_exactly_match_frozen_protocol_and_cannot_be_unavailable():
    """Distinguish a schema-valid incomplete profile from an A00 gate-passing profile."""
    plan = _load_yaml(PLAN_PATH)
    assert set(plan["a00"]["required_physical_parameter_fields"]) == (
        PROTOCOL_PHYSICAL_FIELDS
    )
    complete_profile = _physical_profile_fixture(PROTOCOL_PHYSICAL_FIELDS)
    complete_profile["sha256"] = profile_content_sha256(complete_profile)
    _validate(PHYSICAL_SCHEMA_PATH, complete_profile)
    validate_physical_profile(complete_profile, plan)
    assert _profile_is_gate_complete(complete_profile, PROTOCOL_PHYSICAL_FIELDS)
    complete_profile["parameters"]["torque_constant_n_m_a"] = _measurement(
        "unavailable", None
    )
    complete_profile["sha256"] = profile_content_sha256(complete_profile)
    _validate(PHYSICAL_SCHEMA_PATH, complete_profile)
    assert not _profile_is_gate_complete(complete_profile, PROTOCOL_PHYSICAL_FIELDS)
    with pytest.raises(ContractError, match="unusable field"):
        validate_physical_profile(complete_profile, plan)

    del complete_profile["parameters"]["resistance_ohm"]
    complete_profile["sha256"] = profile_content_sha256(complete_profile)
    with pytest.raises(ContractError, match="fields differ"):
        validate_physical_profile(complete_profile, plan)


def test_effective_candidate_requires_exact_28_fitted_or_lumped_parameters():
    """Prevent a v2 profile from silently adding, dropping, or renaming fit terms."""
    plan = _load_yaml(PLAN_PATH)
    fitting = plan["fitting_protocol"]
    names = {
        f"{scope}.{name}"
        for scope in fitting["parameter_scopes"]
        for category in fitting["parameter_vector_per_scope"].values()
        for name in category
    }
    assert len(names) == 28
    profile = {
        "schema_version": 1,
        "profile_id": "s006-physical-parameter-profile-v2",
        "revision": 2,
        "status": "candidate",
        "hardware_unit_id": "blue-unit-01",
        "parameter_class": "effective-acceleration-v2",
        "parameters": {
            name: _measurement(
                "fitted",
                1.0,
                "rad/s2/(V*duty)"
                if "drive_gain" in name
                else "1/s"
                if "decay" in name
                else "rad/s2",
                "s006-a11-effective-fit-v1",
                "results/s002-acquisition/a11/fit.json",
            )
            for name in sorted(names)
        },
        "fit_protocol_id": fitting["protocol_id"],
        "source_group_ids": fitting["preprocessing"]["fit_groups_only"],
        "limitations": ["Candidate for A11 only."],
        "sha256": "",
    }
    profile["sha256"] = profile_content_sha256(profile)
    validate_physical_profile(profile, plan)

    extra = copy.deepcopy(profile)
    extra["parameters"]["pendulum-detached.undeclared"] = _measurement("fitted", 1.0)
    extra["sha256"] = profile_content_sha256(extra)
    with pytest.raises(ContractError, match="fields differ"):
        validate_physical_profile(extra, plan)


def test_fitting_protocol_is_fully_frozen_before_outcomes():
    """Prevent post-outcome model, optimizer, identifiability, or threshold selection."""
    fitting = _load_yaml(PLAN_PATH)["fitting_protocol"]
    assert fitting["parameter_scopes"] == [
        "pendulum-detached",
        "pendulum-restrained",
    ]
    vector = fitting["parameter_vector_per_scope"]
    assert sum(len(names) for names in vector.values()) == 14
    assert fitting["integration"] == "fixed-step-rk4-0.005s"
    assert fitting["optimizer"]["multistart_seeds"] == [
        606001,
        606002,
        606003,
        606004,
        606005,
    ]
    assert fitting["identifiability"]["bootstrap_seed"] == 606100
    assert fitting["development_permitted_decisions"] == [
        "accept-or-reject-frozen-candidate"
    ]
    assert "change-thresholds" in fitting["development_forbidden_decisions"]
    assert fitting["pass_rule"] == "all-identifiability-and-adequacy-thresholds-pass"
    assert all(value > 0 for value in fitting["adequacy_metrics"].values())


def test_required_record_provenance_keeps_measured_applied_and_derived_distinct():
    """Prevent estimated state or commanded action from masquerading as raw evidence."""
    fields = _load_yaml(PLAN_PATH)["required_record_fields"]
    assert _required_provenance_valid(fields)
    assert "battery_voltage_v" in fields["measured"]
    assert "applied_duty" in fields["applied"]
    assert "arm_position_rad" in fields["derived"]
    assert not set(fields["measured"]) & set(fields["derived"])
    assert {
        "process_instance_id",
        "lease_generation",
        "calibration_instance_id",
    } <= set(fields["identities"])

    assumed_voltage = copy.deepcopy(fields)
    assumed_voltage["measured"].remove("battery_voltage_v")
    assumed_voltage["derived"].append("battery_voltage_v")
    assert not _required_provenance_valid(assumed_voltage)


def test_exact_paths_commands_and_no_pii_are_frozen():
    """Keep downstream handoffs executable and tracked artifacts machine-independent."""
    plan = _load_yaml(PLAN_PATH)
    assert plan["commands"]["validate_contract"] == (
        "PYTHONPATH=python pixi run python -m pidpendulum.s006_contracts plan"
    )
    assert "--all-batches" in plan["commands"]["dry_run_batches"]
    assert "BATCH_ID" in plan["commands"]["preflight_batch"]
    assert all(
        command.startswith("PYTHONPATH=python ")
        for name, command in plan["commands"].items()
        if name
        in {
            "validate_contract",
            "a00_calibration",
            "dry_run_batches",
            "preflight_batch",
            "validate_batch",
        }
    )
    tracked_text = PLAN_PATH.read_text(encoding="utf-8")
    assert "/Users/" not in tracked_text
    assert "@" not in tracked_text


def _calibration_profile_fixture() -> dict:
    """Return a compact calibration profile that exercises both channel contracts."""
    plan = _load_yaml(PLAN_PATH)
    channel = {
        "calibration_instance_id": "cal-instance-01",
        "reference_configuration": "hanging-down",
        "measurements": {"scale": _measurement()},
        "exclusions": [{"minimum_raw": 0, "maximum_raw": 10, "reason": "dead-zone"}],
        "repeatability": {
            "repetition_count": 3,
            "maximum_residual": 1.0,
            "units": "count",
        },
    }
    return {
        "schema_version": 1,
        "profile_id": "s006-calibration-profile-v1",
        "revision": 1,
        "status": "complete",
        "hardware_unit_id": "blue-unit-01",
        "created_from_bundle": "results/s002-acquisition/calibration-profile-v1/",
        "channels": {
            "arm_encoder": copy.deepcopy(channel),
            "pendulum_adc": copy.deepcopy(channel),
        },
        "randomization_evidence": {
            "seed": 600001,
            "generated_orders": {
                category: a00_randomized_order(plan, category)
                for category in plan["a00"]["randomization"]["categories"]
            },
            "completed_orders": {
                category: a00_randomized_order(plan, category)
                for category in plan["a00"]["randomization"]["categories"]
            },
        },
        "sha256": "0" * 64,
    }


def _physical_profile_fixture(required: set[str]) -> dict:
    """Return a direct profile containing every frozen S002 physical field."""
    return {
        "schema_version": 1,
        "profile_id": "s006-physical-parameter-profile-v1",
        "revision": 1,
        "status": "complete",
        "hardware_unit_id": "blue-unit-01",
        "parameter_class": "direct-physical-v1",
        "parameters": {
            name: _measurement(
                status="derived"
                if name
                in {
                    "arm_inertia_kg_m2",
                    "pendulum_pivot_inertia_kg_m2",
                    "gravity_m_s2",
                    "pendulum_coordinate_sign",
                    "torque_constant_n_m_a",
                    "back_emf_v_s_rad",
                    "driver_resistance_ohm",
                    "brake_resistance_ohm",
                }
                else "measured",
                value=1 if name == "pendulum_coordinate_sign" else 1.0,
                units={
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
                }[name],
                method="conventional-standard-gravity-CGPM-1901"
                if name == "gravity_m_s2"
                else f"s006-a00-{name}-v1",
                provenance="CGPM-1901"
                if name == "gravity_m_s2"
                else "results/s002-acquisition/a00/raw.yaml",
            )
            for name in sorted(required)
        },
        "fit_protocol_id": None,
        "source_group_ids": [],
        "limitations": ["No promotion claim."],
        "sha256": "0" * 64,
    }


def _manifest_fixture() -> dict:
    """Return one finalized detached phase with all custody separation identities."""
    return {
        "schema_version": 1,
        "manifest_id": "manifest-01",
        "status": "complete",
        "batch_attempt_id": "s006-detached-batch-attempt-01",
        "batch_id": "s006-detached-batch",
        "group_id": "s002-motor-fit-01",
        "split_role": "fit",
        "phase": "detached",
        "phase_index": 0,
        "plant_scope": "pendulum-detached",
        "calibration_instance_id": "cal-instance-01",
        "identities": {
            "hardware_unit_id": "blue-unit-01",
            "repository_commit": "0" * 40,
            "native_binary_sha256": "0" * 64,
            "experiment_spec_id": "s006-a00-a10-v1",
            "plan_sha256": EXPECTED_PLAN_CONTRACT_SHA256,
            "controller_or_recipe_config_sha256": "0" * 64,
            "calibration_profile_id": "s006-calibration-profile-v1",
            "physical_parameter_profile_id": "s006-physical-parameter-profile-v1",
            "process_instance_id": "process-01",
            "lease_generation": 1,
        },
        "files": [
            {
                "role": role,
                "path": f"results/s002-acquisition/group/{role}.jsonl",
                "sha256": "0" * 64,
                "size_bytes": 1,
                "closed": True,
            }
            for role in (
                "raw-telemetry",
                "scheduler-decisions",
                "phase-separation-ledger",
            )
        ],
        "record_fields": _load_yaml(PLAN_PATH)["required_record_fields"],
        "scheduler_decision_log": {
            "path": "results/s002-acquisition/group/scheduler-decisions.jsonl",
            "sha256": "0" * 64,
            "record_count": 1,
            "fields": _load_yaml(PLAN_PATH)["voltage_scheduler"]["decision_log_fields"],
        },
        "separation_evidence": {
            "previous_manifest_sha256": None,
            "previous_process_instance_id": None,
            "previous_lease_generation": None,
            "previous_log_sha256": None,
            "safe_disarmed_verified": True,
            "previous_process_exited": True,
            "fresh_process_verified": True,
            "fresh_lease_verified": True,
            "state_reset_verified": True,
        },
        "timing": {
            "sample_period_s": 0.005,
            "release_clock": "CLOCK_MONOTONIC",
            "sample_clock": "CLOCK_MONOTONIC",
            "started_monotonic_ns": 1,
            "ended_monotonic_ns": 2,
        },
        "termination": {
            "cause": "complete",
            "safe_output_verified": True,
            "lease_revoked": True,
            "process_exited": True,
        },
        "lineage": {
            "predecessor_attempt_id": None,
            "source_record_start": 0,
            "source_record_end": 1,
            "retry_reason": None,
        },
    }


@pytest.mark.parametrize(
    ("schema_path", "fixture"),
    [
        (CALIBRATION_SCHEMA_PATH, _calibration_profile_fixture),
        (
            PHYSICAL_SCHEMA_PATH,
            lambda: _physical_profile_fixture(PROTOCOL_PHYSICAL_FIELDS),
        ),
        (MANIFEST_SCHEMA_PATH, _manifest_fixture),
    ],
)
def test_profile_and_manifest_fixtures_validate(schema_path: Path, fixture):
    """Exercise each new schema with a positive document before adverse mutations."""
    _validate(schema_path, fixture())


def test_golden_schedule_and_fit_equation_are_language_independent():
    """Freeze block IDs, balanced ordering, hashing, and equation arithmetic."""
    plan = _load_yaml(PLAN_PATH)
    fixture = _load_yaml(ROOT / "tests/fixtures/s006/golden_contract_v1.yaml")
    assert fixture["plan_contract_sha256"] == EXPECTED_PLAN_CONTRACT_SHA256
    case = fixture["case"]
    actual = golden_phase_order(
        plan, case["batch_id"], case["group_id"], case["voltage_stratum"]
    )
    assert actual[: len(fixture["first_block_ids"])] == fixture["first_block_ids"]
    for trace in fixture["full_schedule_digests"]:
        sequence = golden_phase_order(
            plan, trace["batch_id"], trace["group_id"], trace["voltage_stratum"]
        )
        digest = hashlib.sha256(
            json.dumps(sequence, separators=(",", ":")).encode()
        ).hexdigest()
        assert digest == trace["sha256"]
    for category, expected in fixture["a00_order_digests"].items():
        order = a00_randomized_order(plan, category)
        assert len(order) == expected["trial_count"]
        assert (
            hashlib.sha256(
                json.dumps(order, separators=(",", ":")).encode()
            ).hexdigest()
            == expected["sha256"]
        )
    for item in fixture["fit_equation_cases"]:
        values = item["inputs"]
        acceleration = (
            values["gain"] * values["battery_voltage_v"] * values["applied_duty"]
            - values["decay_per_s"] * values["arm_velocity_rad_s"]
            - values["coulomb_rad_s2"] * math.tanh(values["arm_velocity_rad_s"] / 0.25)
        )
        assert acceleration == pytest.approx(
            item["expected_acceleration_rad_s2"], abs=1e-12
        )


def test_profile_semantics_reject_types_units_methods_hardware_and_role_leakage():
    """Block unusable A00 values and any development-group path into fitting."""
    plan = _load_yaml(PLAN_PATH)
    direct = _physical_profile_fixture(PROTOCOL_PHYSICAL_FIELDS)
    direct["sha256"] = profile_content_sha256(direct)
    validate_physical_profile(direct, plan)
    for key, value in (
        ("value", "banana"),
        ("units", "seconds"),
        ("method", "invented"),
        ("method", "s006-a00-completely-invented"),
        ("provenance", "results/s002-acquisition/unrelated/file.yaml"),
        ("hardware_unit_id", "other-unit"),
    ):
        mutation = copy.deepcopy(direct)
        mutation["parameters"]["gravity_m_s2"][key] = value
        mutation["sha256"] = profile_content_sha256(mutation)
        with pytest.raises(ContractError):
            validate_physical_profile(mutation, plan)

    fitting = plan["fitting_protocol"]
    names = {
        f"{scope}.{name}"
        for scope in fitting["parameter_scopes"]
        for values in fitting["parameter_vector_per_scope"].values()
        for name in values
    }
    effective = {
        "schema_version": 1,
        "profile_id": "s006-physical-parameter-profile-v2",
        "revision": 2,
        "status": "candidate",
        "hardware_unit_id": "blue-unit-01",
        "parameter_class": "effective-acceleration-v2",
        "parameters": {
            name: _measurement(
                "fitted",
                1.0,
                "rad/s2/(V*duty)"
                if "drive_gain" in name
                else "1/s"
                if "decay" in name
                else "rad/s2",
                "s006-a11-effective-fit-v1",
                "results/s002-acquisition/a11/fit.json",
            )
            for name in names
        },
        "fit_protocol_id": fitting["protocol_id"],
        "source_group_ids": fitting["preprocessing"]["fit_groups_only"],
        "limitations": ["Candidate only."],
        "sha256": "",
    }
    effective["sha256"] = profile_content_sha256(effective)
    validate_physical_profile(effective, plan)
    effective["source_group_ids"] = ["s002-motor-development-01"]
    effective["sha256"] = profile_content_sha256(effective)
    with pytest.raises(ContractError, match="fit-group lineage"):
        validate_physical_profile(effective, plan)


def test_manifest_binds_plan_scheduler_roles_and_phase_predecessor():
    """Prevent self-asserted separation or substituted scheduler evidence."""
    plan = _load_yaml(PLAN_PATH)
    manifest = _manifest_fixture()
    validate_manifest(manifest, plan)
    mutations = []
    wrong_plan = copy.deepcopy(manifest)
    wrong_plan["identities"]["plan_sha256"] = "f" * 64
    mutations.append(wrong_plan)
    wrong_log = copy.deepcopy(manifest)
    wrong_log["scheduler_decision_log"]["sha256"] = "f" * 64
    mutations.append(wrong_log)
    duplicate = copy.deepcopy(manifest)
    duplicate["files"][2]["role"] = "raw-telemetry"
    mutations.append(duplicate)
    for mutation in mutations:
        with pytest.raises(ContractError):
            validate_manifest(mutation, plan)

    later = _manifest_fixture()
    later["group_id"] = "s002-motor-fit-04"
    later["phase_index"] = 1
    with pytest.raises(ContractError, match="lacks predecessor"):
        validate_manifest(later, plan)
    later["separation_evidence"].update(
        previous_manifest_sha256="1" * 64,
        previous_process_instance_id="process-00",
        previous_lease_generation=2,
        previous_log_sha256="2" * 64,
    )
    validate_manifest(later, plan)


def test_manifest_chain_rejects_arbitrary_skipped_and_cross_attempt_predecessors():
    """Bind each later phase to the immediately preceding safe manifest evidence."""
    plan = _load_yaml(PLAN_PATH)
    first = _manifest_fixture()
    later = _manifest_fixture()
    later["manifest_id"] = "manifest-02"
    later["group_id"] = "s002-motor-fit-04"
    later["phase_index"] = 1
    later["identities"]["process_instance_id"] = "process-02"
    later["identities"]["lease_generation"] = 2
    later["separation_evidence"].update(
        previous_manifest_sha256=canonical_sha256(first),
        previous_process_instance_id=first["identities"]["process_instance_id"],
        previous_lease_generation=first["identities"]["lease_generation"],
        previous_log_sha256=next(
            item["sha256"] for item in first["files"] if item["role"] == "raw-telemetry"
        ),
    )
    validate_manifest_chain([first, later], plan)

    arbitrary = copy.deepcopy(later)
    arbitrary["separation_evidence"]["previous_manifest_sha256"] = "f" * 64
    with pytest.raises(ContractError, match="manifest hash differs"):
        validate_manifest_chain([first, arbitrary], plan)
    skipped = copy.deepcopy(later)
    skipped["phase_index"] = 2
    skipped["group_id"] = "s002-motor-fit-02"
    with pytest.raises(ContractError, match="skips a phase"):
        validate_manifest_chain([first, skipped], plan)
    cross_attempt = copy.deepcopy(later)
    cross_attempt["batch_attempt_id"] = "s006-detached-batch-attempt-02"
    with pytest.raises(ContractError, match="crosses batch identity"):
        validate_manifest_chain([first, cross_attempt], plan)


def test_metric_population_and_feasibility_rules_are_unambiguous():
    """Keep fitting separate from acceptance and make sparse voltage data actionable."""
    contract = _load_yaml(PLAN_PATH)["fitting_protocol"]["metric_contract"]
    adequacy = _load_yaml(PLAN_PATH)["fitting_protocol"]["adequacy_metrics"]
    fixture = _load_yaml(ROOT / "tests/fixtures/s006/golden_contract_v1.yaml")[
        "metric_boundary_case"
    ]
    assert contract["fit_diagnostics_population"] == "fit-groups-only"
    assert contract["acceptance_population"] == "development-group-only"
    assert contract["minimum_windows_per_required_development_cell"] == 8
    assert adequacy["required_cells_meeting_minimum_windows_fraction"] == 1.0
    assert "required_cells_with_minimum_25_windows_fraction" not in adequacy
    assert fixture["development_windows_by_cell"][fixture["below_threshold_cell"]] == 7
    assert fixture["development_windows_by_cell"][fixture["threshold_cell"]] == 8
    assert fixture["development_windows_by_cell"][fixture["above_threshold_cell"]] == 9
    assert all(
        fixture["development_windows_by_cell"][index] >= 8
        for index in fixture["required_observed_cells"]
    )
    assert (
        contract["absent_voltage_bin_disposition"]
        == fixture["absent_voltage_bin_disposition"]
    )


def test_golden_scheduler_trace_covers_counts_hysteresis_and_retry_membership():
    """Replay state-dependent scheduling paths omitted by a simple order prefix."""
    plan = _load_yaml(PLAN_PATH)
    pending = construct_phase_blocks(plan, "s002-motor-fit-01", "detached")
    first = scheduler_decision(plan, "s006-detached-batch", "high", pending, {})
    assert first["selected_block_id"] == "s002-motor-fit-01:detached:r02:neg:d070:brake"
    assert set(first) == {
        "eligible_block_ids",
        "imbalance_scores",
        "random_priorities",
        "selected_block_id",
        "reason",
    }
    selected = next(
        block for block in pending if block["block_id"] == first["selected_block_id"]
    )
    counts = {
        ("direction", selected["direction"]): 1,
        ("duty", selected["absolute_duty"]): 1,
        ("bridge", selected["terminal_bridge_mode"]): 1,
    }
    pending.remove(selected)
    second = scheduler_decision(plan, "s006-detached-batch", "high", pending, counts)
    assert (
        second["selected_block_id"] == "s002-motor-fit-01:detached:r03:pos:d045:coast"
    )
    assert voltage_stratum(plan, "low", [7.55] * 200) == "nominal"
    assert voltage_stratum(plan, "nominal", [8.04] * 200) == "nominal"
    assert voltage_stratum(plan, "nominal", [8.05] * 200) == "high"
    fixture = _load_yaml(ROOT / "tests/fixtures/s006/golden_contract_v1.yaml")[
        "retry_case"
    ]
    assert (
        retry_phase_order(
            plan,
            fixture["batch_id"],
            fixture["attempt_id"],
            fixture["terminal_statuses"],
        )
        == fixture["expected_order"]
    )


def test_manifest_rejects_missing_identity_assumed_voltage_and_role_leakage():
    """Reject the principal custody/provenance attacks before physical collection."""
    manifest = _manifest_fixture()
    validate_manifest(manifest, _load_yaml(PLAN_PATH))
    missing_identity = copy.deepcopy(manifest)
    del missing_identity["identities"]["lease_generation"]
    with pytest.raises(jsonschema.ValidationError):
        _validate(MANIFEST_SCHEMA_PATH, missing_identity)

    holdout_relabel = copy.deepcopy(manifest)
    holdout_relabel["split_role"] = "holdout"
    with pytest.raises(jsonschema.ValidationError):
        _validate(MANIFEST_SCHEMA_PATH, holdout_relabel)

    mismatched_role = copy.deepcopy(manifest)
    mismatched_role["split_role"] = "development"
    with pytest.raises(jsonschema.ValidationError):
        _validate(MANIFEST_SCHEMA_PATH, mismatched_role)

    mismatched_phase = copy.deepcopy(manifest)
    mismatched_phase["phase"] = "restrained"
    with pytest.raises(jsonschema.ValidationError):
        _validate(MANIFEST_SCHEMA_PATH, mismatched_phase)

    unfinished_complete_log = copy.deepcopy(manifest)
    unfinished_complete_log["files"][0]["closed"] = False
    with pytest.raises(jsonschema.ValidationError):
        _validate(MANIFEST_SCHEMA_PATH, unfinished_complete_log)

    wrong_record_contract = _manifest_fixture()
    wrong_record_contract["record_fields"]["measured"].remove("battery_voltage_v")
    with pytest.raises(ContractError, match="record provenance differs"):
        validate_manifest(wrong_record_contract, _load_yaml(PLAN_PATH))

    personal_hardware_id = copy.deepcopy(manifest)
    personal_hardware_id["identities"]["hardware_unit_id"] = "user@example.com"
    with pytest.raises(jsonschema.ValidationError):
        _validate(MANIFEST_SCHEMA_PATH, personal_hardware_id)


def test_calibration_schema_rejects_missing_units_provenance_and_uncertainty():
    """Ensure a numeric calibration cannot lose the context required to reproduce it."""
    for field in ("units", "provenance", "uncertainty"):
        profile = _calibration_profile_fixture()
        del profile["channels"]["pendulum_adc"]["measurements"]["scale"][field]
        with pytest.raises(jsonschema.ValidationError):
            _validate(CALIBRATION_SCHEMA_PATH, profile)


def test_complete_calibration_requires_exact_usable_fields_and_content_hash():
    """Make complete status mechanically stronger than mere schema validity."""
    plan = _load_yaml(PLAN_PATH)
    profile = _calibration_profile_fixture()
    expected = {
        "arm_encoder": plan["a00"]["methods"]["arm_encoder"]["outputs"],
        "pendulum_adc": plan["a00"]["methods"]["pendulum_adc"]["outputs"],
    }
    for channel, names in expected.items():
        contracts = {
            "counts_per_revolution": (1080.0, "count/revolution"),
            "coordinate_sign": (1, "1"),
            "zero_reference_count": (0, "count"),
            "counts_per_radian": (651.7, "count/rad"),
            "hanging_reference_count": (3938, "count"),
            "dead_zone_intervals": ([[3950, 4095], [0, 20]], "count"),
            "maximum_repeatability_residual_count": (12.0, "count"),
        }
        profile["channels"][channel]["measurements"] = {
            name: _measurement(
                status={
                    "counts_per_revolution": "derived",
                    "coordinate_sign": "derived",
                    "zero_reference_count": "measured",
                    "counts_per_radian": "derived",
                    "hanging_reference_count": "measured",
                    "dead_zone_intervals": "measured",
                    "maximum_repeatability_residual_count": "derived",
                }[name],
                value=contracts[name][0],
                units=contracts[name][1],
                method=f"s006-a00-{name}-v1",
            )
            for name in names
        }
    profile["sha256"] = profile_content_sha256(profile)
    validate_calibration_profile(profile, plan)

    reordered = copy.deepcopy(profile)
    reordered["randomization_evidence"]["completed_orders"][
        "encoder_directions"
    ].reverse()
    reordered["sha256"] = profile_content_sha256(reordered)
    with pytest.raises(ContractError, match="completed order differs"):
        validate_calibration_profile(reordered, plan)

    unavailable = copy.deepcopy(profile)
    unavailable["channels"]["pendulum_adc"]["measurements"][
        "hanging_reference_count"
    ] = _measurement("unavailable", None)
    unavailable["sha256"] = profile_content_sha256(unavailable)
    with pytest.raises(ContractError, match="unusable field"):
        validate_calibration_profile(unavailable, plan)

    bad_hash = copy.deepcopy(profile)
    bad_hash["channels"]["arm_encoder"]["measurements"]["coordinate_sign"]["value"] = -1
    with pytest.raises(ContractError, match="content hash mismatch"):
        validate_calibration_profile(bad_hash, plan)
