"""Output-disabled A10 planning, dry-run evidence, and custody validation.

This module deliberately has no motor or native-runtime adapter.  Its only actuator
backend rejects every nonzero request, which makes the WS04 dry run structurally
incapable of energizing hardware.  A future powered runner must be a separate,
explicitly authorized integration that consumes the artifacts validated here.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import os
import shutil
import statistics
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable

import yaml

from pidpendulum.s006_contracts import (
    EXPECTED_PLAN_CONTRACT_SHA256,
    canonical_sha256,
    construct_phase_blocks,
    load_mapping,
    retry_phase_order,
    scheduler_decision,
    validate_manifest,
    validate_manifest_chain,
    validate_plan,
    voltage_stratum,
)

ROOT = Path(__file__).parents[2]
DEFAULT_PLAN_PATH = ROOT / "config/experiments/s006_a00_a10.yaml"
DEFAULT_RECIPE_PATH = ROOT / "config/experiments/s006_a10_recipe.yaml"
SAMPLE_PERIOD_NS = 5_000_000


class AcquisitionError(RuntimeError):
    """Reject an unsafe, ambiguous, incomplete, or custody-invalid A10 action."""


class PartialBatchError(AcquisitionError):
    """Report a safely published partial attempt after an unexpected failure."""

    def __init__(self, path: Path, cause: str):
        """Retain the immutable bundle path and bounded failure description."""
        super().__init__(f"partial batch retained at {path}: {cause}")
        self.path = path
        self.cause = cause


class NoOutputBackend:
    """Dry-run actuator whose public contract can represent only safe output.

    The class neither imports nor receives a motor interface.  Calling ``apply``
    with anything except zero duty and standby is a programming error rather than
    a simulated success, so an accidental powered recipe cannot pass a dry run.
    """

    def apply(self, duty: float, bridge: str) -> tuple[float, str]:
        """Return safe output or reject a request that could imply energization."""
        if duty != 0.0 or bridge != "standby":
            raise AcquisitionError("output-disabled backend rejects nonzero output")
        return 0.0, "standby"


@dataclass
class LocalProgressLease:
    """Model Blue-local progress supervision without wall-clock sleeping.

    ``now_s`` is supplied by the caller to make expiry deterministic in tests.
    A renewal must advance both time and sequence.  Expiry is terminal and always
    maps to safe output; a remote Mac connection is intentionally absent.
    """

    duration_s: float
    generation: int
    deadline_s: float
    sequence: int = 0
    expired: bool = False

    def renew(self, now_s: float, sequence: int) -> None:
        """Extend a live generation only for a strictly newer progress sequence."""
        if self.expired or now_s > self.deadline_s:
            self.expired = True
            raise AcquisitionError("local orchestrator lease expired")
        if sequence <= self.sequence:
            raise AcquisitionError("lease renewal did not advance progress")
        self.sequence = sequence
        self.deadline_s = now_s + self.duration_s

    def check(self, now_s: float) -> tuple[float, str]:
        """Return safe output after expiry, otherwise the dry-run safe state."""
        if now_s > self.deadline_s:
            self.expired = True
        return 0.0, "standby"


def load_recipe(path: Path = DEFAULT_RECIPE_PATH) -> dict[str, Any]:
    """Load and validate the immutable output-disabled WS04 recipe."""
    document = load_mapping(path)
    if document.get("experiment_id") != "s006-a10-output-disabled-dry-run-v1":
        raise AcquisitionError("unexpected experiment recipe identity")
    if document.get("backend") != "structural-no-output-v1":
        raise AcquisitionError("experiment backend is not structural no-output")
    if document.get("required_capabilities") != []:
        raise AcquisitionError("dry-run recipe cannot require hardware capabilities")
    try:
        recipe = copy.deepcopy(document["limits"]["s006"])
    except (KeyError, TypeError) as error:
        raise AcquisitionError("missing S006 recipe contract") from error
    recipe["_source_sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
    required = {
        "schema_version",
        "recipe_id",
        "plan_contract_sha256",
        "mode",
        "actuator_backend",
        "structural_interlocks",
        "timing",
        "local_supervision",
        "operator_indication",
        "calibration_binding",
        "dry_run_identities",
        "synthetic_voltage_traces",
        "commands",
        "_source_sha256",
    }
    if set(recipe) != required:
        raise AcquisitionError("recipe fields differ from output-disabled v1 contract")
    if recipe["plan_contract_sha256"] != EXPECTED_PLAN_CONTRACT_SHA256:
        raise AcquisitionError("recipe binds another S006 plan")
    interlocks = recipe["structural_interlocks"]
    if (
        recipe["mode"] != "output-disabled"
        or recipe["actuator_backend"] != "structural-no-output-v1"
    ):
        raise AcquisitionError("recipe is not structurally output-disabled")
    if interlocks != {
        "accepts_nonzero_output": False,
        "opens_motor_device": False,
        "starts_native_powered_runtime": False,
        "applied_duty": 0.0,
        "applied_bridge": "standby",
    }:
        raise AcquisitionError("output-disabled interlocks changed")
    return recipe


def validate_plan_recipe(plan: dict[str, Any], recipe: dict[str, Any]) -> None:
    """Bind recipe timing, safety, and plan identity before generating evidence."""
    validate_plan(plan)
    if recipe["plan_contract_sha256"] != EXPECTED_PLAN_CONTRACT_SHA256:
        raise AcquisitionError("recipe/plan identity mismatch")
    timing = recipe["timing"]
    boundary = plan["phase_boundary"]
    expected = {
        "sample_period_s": 0.005,
        "zero_output_settling_s": boundary["zero_output_minimum_s"],
        "settled_window_s": boundary["settled_window_s"],
        "maximum_abs_arm_rate_rad_s": boundary["maximum_abs_arm_rate_rad_s"],
        "batch_deadline_s": plan["safety_contract"]["batch_deadline_s"],
    }
    if timing != expected:
        raise AcquisitionError("recipe timing differs from frozen plan")
    supervision = recipe["local_supervision"]
    if supervision["lease_duration_s"] != plan["safety_contract"]["lease_duration_s"]:
        raise AcquisitionError("recipe lease duration differs")
    if (
        supervision["renewal_period_s"]
        != plan["safety_contract"]["lease_renewal_period_s"]
    ):
        raise AcquisitionError("recipe lease renewal differs")
    if supervision["remote_connection_required_after_start"] is not False:
        raise AcquisitionError("batch cannot depend on remote connection after start")


def block_plan(plan: dict[str, Any], batch_id: str, group_id: str) -> dict[str, Any]:
    """Generate stable blocks plus all voltage-stratum priorities for one phase."""
    batch = _batch(plan, batch_id)
    blocks = construct_phase_blocks(plan, group_id, batch["phase"])
    priorities = {
        stratum: {
            block["block_id"]: scheduler_decision(plan, batch_id, stratum, [block], {})[
                "random_priorities"
            ][block["block_id"]]
            for block in blocks
        }
        for stratum in ("low", "nominal", "high")
    }
    return {
        "batch_id": batch_id,
        "group_id": group_id,
        "phase": batch["phase"],
        "blocks": blocks,
        "priorities": priorities,
    }


def settled_voltage_stratum(
    plan: dict[str, Any], samples: list[float], previous: str | None
) -> tuple[float, str]:
    """Classify exactly 200 measured volts or reject missing/out-of-range input."""
    expected_count = plan["voltage_scheduler"]["transition_confirmation_samples"]
    if len(samples) != expected_count or any(
        not isinstance(value, (int, float)) for value in samples
    ):
        raise AcquisitionError("settled voltage requires 200 numeric measured samples")
    settled = round(statistics.median(samples), 2)
    limits = plan["safety_contract"]
    if (
        not limits["minimum_battery_voltage_v"]
        <= settled
        <= limits["maximum_battery_voltage_v"]
    ):
        raise AcquisitionError("settled voltage is outside safe range")
    if previous is not None:
        return settled, voltage_stratum(plan, previous, samples)
    for name, bounds in plan["voltage_scheduler"]["initial_strata_v"].items():
        if bounds[0] <= settled <= bounds[1]:
            return settled, name
    raise AcquisitionError("settled voltage did not map to an initial stratum")


def schedule_phase(
    plan: dict[str, Any], batch_id: str, group_id: str, traces: Iterable[list[float]]
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """Schedule every block from measured traces without cross-stratum substitution."""
    batch = _batch(plan, batch_id)
    pending = construct_phase_blocks(plan, group_id, batch["phase"])
    counts: dict[tuple[str, str, Any], int] = {}
    decisions: list[dict[str, Any]] = []
    previous: str | None = None
    trace_iterator = iter(traces)
    while pending:
        try:
            trace = next(trace_iterator)
        except StopIteration as error:
            raise AcquisitionError(
                "no measured voltage trace for pending block"
            ) from error
        settled, selected_stratum = settled_voltage_stratum(plan, trace, previous)
        stratum_counts = {
            (dimension, value): count
            for (stratum, dimension, value), count in counts.items()
            if stratum == selected_stratum
        }
        decision = scheduler_decision(
            plan, batch_id, selected_stratum, pending, stratum_counts
        )
        decision = {
            "settled_voltage_v": settled,
            "previous_stratum": previous,
            "selected_stratum": selected_stratum,
            **decision,
        }
        selected = next(
            block
            for block in pending
            if block["block_id"] == decision["selected_block_id"]
        )
        pending.remove(selected)
        for dimension, value in (
            ("direction", selected["direction"]),
            ("duty", selected["absolute_duty"]),
            ("bridge", selected["terminal_bridge_mode"]),
        ):
            key = (selected_stratum, dimension, value)
            counts[key] = counts.get(key, 0) + 1
        decisions.append(decision)
        previous = selected_stratum
    try:
        next(trace_iterator)
    except StopIteration:
        return decisions, []
    raise AcquisitionError("unused voltage traces make schedule provenance ambiguous")


def no_eligible_disposition(plan: dict[str, Any], pending: list[dict[str, Any]]) -> str:
    """Return the frozen non-waiting disposition when no block is eligible."""
    if pending:
        raise AcquisitionError("coverage_pending applies only to an empty eligible set")
    return plan["voltage_scheduler"]["no_eligible_block_action"]


def calibration_reference_valid(
    recipe: dict[str, Any],
    batch_id: str,
    expected_count: int | None,
    observed_count: int | None,
) -> bool:
    """Require a fresh restrained reference while detached dry runs need none."""
    if batch_id == "s006-detached-batch":
        return True
    if expected_count is None or observed_count is None:
        return False
    tolerance = recipe["calibration_binding"]["hanging_reference_tolerance_count"]
    return abs(observed_count - expected_count) <= tolerance


def run_dry_batch(
    plan: dict[str, Any],
    recipe: dict[str, Any],
    output_root: Path,
    batch_id: str,
    *,
    attempt_number: int = 1,
    expected_reference_count: int | None = None,
    observed_reference_count: int | None = None,
    abort_after_phase: int | None = None,
    prior_attempt: Path | None = None,
    retry_reason: str | None = None,
) -> Path:
    """Write one atomic initial or hash-linked retry attempt without motor access.

    ``abort_after_phase`` is fault injection for tests: completed phases remain
    immutable and no later phase is created. A retry requires the immediately prior
    attempt, preserves its completed groups, and derives order from terminal status.
    """
    validate_plan_recipe(plan, recipe)
    batch = _batch(plan, batch_id)
    if not calibration_reference_valid(
        recipe, batch_id, expected_reference_count, observed_reference_count
    ):
        raise AcquisitionError("missing or stale post-attachment calibration reference")
    destination = output_root / f"{batch_id}-attempt-{attempt_number:02d}"
    if destination.exists():
        raise AcquisitionError("dry-run destination already exists")
    prior_index: dict[str, Any] | None = None
    prior_manifests: list[dict[str, Any]] = []
    if attempt_number == 1:
        if prior_attempt is not None or retry_reason is not None:
            raise AcquisitionError("initial attempt cannot name retry lineage")
        phase_statuses = {group: "not-started" for group in batch["phase_group_order"]}
        execution_groups = list(batch["phase_group_order"])
    else:
        if prior_attempt is None or not retry_reason:
            raise AcquisitionError("retry attempt requires prior attempt and reason")
        prior_manifests = validate_batch_bundle(prior_attempt, plan)
        prior_index = load_mapping(prior_attempt / "batch-index.yaml")
        expected_prior_id = _attempt_id(batch_id, attempt_number - 1)
        if (
            prior_index.get("batch_id") != batch_id
            or prior_index.get("batch_attempt_id") != expected_prior_id
        ):
            raise AcquisitionError("retry predecessor is another batch or attempt")
        phase_statuses = copy.deepcopy(prior_index["phase_statuses"])
        execution_groups = retry_phase_order(
            plan,
            batch_id,
            _attempt_id(batch_id, attempt_number),
            phase_statuses,
        )
        if not execution_groups:
            raise AcquisitionError("prior attempt has no retry-eligible phase")
    output_root.mkdir(parents=True, exist_ok=True)
    temporary = Path(tempfile.mkdtemp(prefix=f".{batch_id}-", dir=output_root))
    manifests: list[dict[str, Any]] = []
    manifest_paths: list[str] = []
    previous = prior_manifests[-1] if prior_manifests else None
    operator_aborted = False
    try:
        for execution_index, group_id in enumerate(execution_groups):
            if abort_after_phase is not None and execution_index > abort_after_phase:
                phase_statuses[group_id] = "aborted"
                operator_aborted = True
                break
            phase_index = batch["phase_group_order"].index(group_id)
            manifest = _write_dry_phase(
                plan,
                recipe,
                temporary,
                batch,
                group_id,
                phase_index,
                execution_index,
                attempt_number,
                previous,
                prior_index["batch_attempt_id"] if prior_index else None,
                retry_reason,
            )
            manifests.append(manifest)
            manifest_paths.append(f"phase-{execution_index:02d}/manifest.yaml")
            phase_statuses[group_id] = "complete"
            previous = manifest
        _validate_attempt_manifests(
            manifests, plan, prior_index=prior_index, prior_manifests=prior_manifests
        )
        index = _batch_index(
            batch_id,
            attempt_number,
            manifest_paths,
            phase_statuses,
            prior_attempt,
            prior_index,
            retry_reason,
            failure=(
                {
                    "cause": "operator_abort",
                    "safe_output_verified": True,
                    "completed_phase_count": len(manifests),
                }
                if operator_aborted
                else None
            ),
        )
        _write_yaml_atomic(temporary / "batch-index.yaml", index)
        os.replace(temporary, destination)
    except Exception as error:
        if manifests:
            failed_group = next(
                (
                    group
                    for group in execution_groups
                    if phase_statuses[group] != "complete"
                ),
                None,
            )
            if failed_group is not None:
                phase_statuses[failed_group] = "failed"
            index = _batch_index(
                batch_id,
                attempt_number,
                manifest_paths,
                phase_statuses,
                prior_attempt,
                prior_index,
                retry_reason,
                failure={
                    "cause": "logging_failed",
                    "exception_type": type(error).__name__,
                    "safe_output_verified": True,
                    "completed_phase_count": len(manifests),
                },
            )
            _write_yaml_atomic(temporary / "batch-index.yaml", index)
            os.replace(temporary, destination)
            raise PartialBatchError(destination, type(error).__name__) from error
        shutil.rmtree(temporary, ignore_errors=True)
        raise
    return destination


def _batch_index(
    batch_id: str,
    attempt_number: int,
    manifest_paths: list[str],
    phase_statuses: dict[str, str],
    prior_attempt: Path | None,
    prior_index: dict[str, Any] | None,
    retry_reason: str | None,
    failure: dict[str, Any] | None,
) -> dict[str, Any]:
    """Create batch-level retry, terminal-status, and partial-failure custody."""
    predecessor_id = prior_index["batch_attempt_id"] if prior_index else None
    predecessor_hash = (
        _file_sha256(prior_attempt / "batch-index.yaml") if prior_attempt else None
    )
    return {
        "schema_version": 1,
        "batch_id": batch_id,
        "batch_attempt_id": _attempt_id(batch_id, attempt_number),
        "output_disabled": True,
        "complete": all(status == "complete" for status in phase_statuses.values()),
        "manifest_paths": manifest_paths,
        "phase_statuses": phase_statuses,
        "predecessor_attempt_id": predecessor_id,
        "predecessor_batch_index_sha256": predecessor_hash,
        "retry_reason": retry_reason,
        "failure": failure,
    }


def _validate_attempt_manifests(
    manifests: list[dict[str, Any]],
    plan: dict[str, Any],
    *,
    prior_index: dict[str, Any] | None,
    prior_manifests: list[dict[str, Any]],
) -> None:
    """Validate an initial chain or a retry chain spanning the prior attempt."""
    if not manifests:
        raise AcquisitionError("attempt contains no completed phase evidence")
    if prior_index is None:
        validate_manifest_chain(manifests, plan)
        return
    previous = prior_manifests[-1]
    for manifest in manifests:
        validate_manifest(manifest, plan)
        if (
            manifest["lineage"]["predecessor_attempt_id"]
            != prior_index["batch_attempt_id"]
        ):
            raise AcquisitionError("retry manifest lacks predecessor attempt lineage")
        if not manifest["lineage"]["retry_reason"]:
            raise AcquisitionError("retry manifest lacks retry reason")
        separation = manifest["separation_evidence"]
        previous_raw = next(
            item for item in previous["files"] if item["role"] == "raw-telemetry"
        )
        if separation["previous_manifest_sha256"] != canonical_sha256(previous):
            raise AcquisitionError("retry predecessor manifest hash differs")
        if (
            separation["previous_process_instance_id"]
            != previous["identities"]["process_instance_id"]
        ):
            raise AcquisitionError("retry predecessor process differs")
        if (
            separation["previous_lease_generation"]
            != previous["identities"]["lease_generation"]
        ):
            raise AcquisitionError("retry predecessor lease differs")
        if separation["previous_log_sha256"] != previous_raw["sha256"]:
            raise AcquisitionError("retry predecessor log differs")
        previous = manifest


def validate_batch_bundle(
    path: Path, plan: dict[str, Any], prior_attempt: Path | None = None
) -> list[dict[str, Any]]:
    """Rehash and validate an initial or mechanically linked retry attempt."""
    index = load_mapping(path / "batch-index.yaml")
    if index.get("output_disabled") is not True:
        raise AcquisitionError("bundle does not prove output-disabled execution")
    manifests: list[dict[str, Any]] = []
    for relative in index["manifest_paths"]:
        phase_directory = path / Path(relative).parent
        manifest = load_mapping(path / relative)
        for file_item in manifest["files"]:
            actual_path = phase_directory / Path(file_item["path"]).name
            if not actual_path.is_file():
                raise AcquisitionError(f"missing evidence file: {actual_path.name}")
            if _file_sha256(actual_path) != file_item["sha256"]:
                raise AcquisitionError(f"evidence hash mismatch: {actual_path.name}")
        records = _load_jsonl(phase_directory / "raw-telemetry.jsonl")
        validate_records(records, plan)
        decisions = _load_jsonl(phase_directory / "scheduler-decisions.jsonl")
        phase_quality_report(records, decisions, plan)
        manifests.append(manifest)
    predecessor_id = index.get("predecessor_attempt_id")
    prior_index: dict[str, Any] | None = None
    prior_manifests: list[dict[str, Any]] = []
    if predecessor_id is not None:
        prior_path = prior_attempt or path.parent / predecessor_id
        if not prior_path.is_dir():
            raise AcquisitionError("retry predecessor bundle is unavailable")
        prior_manifests = validate_batch_bundle(prior_path, plan)
        prior_index = load_mapping(prior_path / "batch-index.yaml")
        if prior_index["batch_id"] != index["batch_id"]:
            raise AcquisitionError("retry predecessor belongs to another batch")
        if prior_index["batch_attempt_id"] != predecessor_id:
            raise AcquisitionError("retry predecessor attempt identity differs")
        if _file_sha256(prior_path / "batch-index.yaml") != index.get(
            "predecessor_batch_index_sha256"
        ):
            raise AcquisitionError("retry predecessor batch index hash differs")
        expected_order = retry_phase_order(
            plan,
            index["batch_id"],
            index["batch_attempt_id"],
            prior_index["phase_statuses"],
        )
        observed_order = [item["group_id"] for item in manifests]
        if observed_order != expected_order[: len(observed_order)]:
            raise AcquisitionError("retry manifest order differs from frozen priority")
        completed_prior = {
            group
            for group, status in prior_index["phase_statuses"].items()
            if status == "complete"
        }
        if completed_prior & set(observed_order):
            raise AcquisitionError("retry reruns a completed prior phase")
    elif prior_attempt is not None:
        raise AcquisitionError("initial attempt cannot accept predecessor bundle")
    _validate_attempt_manifests(
        manifests, plan, prior_index=prior_index, prior_manifests=prior_manifests
    )
    for previous, current in zip(manifests, manifests[1:]):
        if (
            previous["timing"]["ended_monotonic_ns"]
            >= current["timing"]["started_monotonic_ns"]
        ):
            raise AcquisitionError("phase clocks overlap or fail to advance")
    if manifests:
        duration_s = (
            manifests[-1]["timing"]["ended_monotonic_ns"]
            - manifests[0]["timing"]["started_monotonic_ns"]
        ) / 1e9
        if duration_s > plan["safety_contract"]["batch_deadline_s"]:
            raise AcquisitionError("batch timing exceeds frozen deadline")
    complete_from_status = all(
        status == "complete" for status in index["phase_statuses"].values()
    )
    if index["complete"] != complete_from_status:
        raise AcquisitionError("batch completion flag disagrees with phase statuses")
    observed_complete = {item["group_id"] for item in manifests}
    for group, status in index["phase_statuses"].items():
        if (
            status == "complete"
            and group not in observed_complete
            and (
                prior_index is None
                or prior_index["phase_statuses"].get(group) != "complete"
            )
        ):
            raise AcquisitionError("completed phase has no retained manifest")
    if not index["complete"] and index.get("failure") is None:
        raise AcquisitionError("partial attempt lacks failure metadata")
    return manifests


def validate_records(records: list[dict[str, Any]], plan: dict[str, Any]) -> None:
    """Reject missing provenance, invalid clocks, fabricated voltage, or output."""
    if not records:
        raise AcquisitionError("phase has no telemetry")
    required = set().union(*map(set, plan["required_record_fields"].values()))
    prior_release: int | None = None
    for record in records:
        missing = required - set(record)
        if missing:
            raise AcquisitionError(f"telemetry missing fields: {sorted(missing)}")
        if record["battery_voltage_v"] is None:
            raise AcquisitionError("measured battery voltage is missing")
        if record["raw_validity"] is not True or record["state_validity"] is not True:
            raise AcquisitionError("complete dry-run telemetry contains invalid state")
        if record["faults"] != 0:
            raise AcquisitionError("complete dry-run telemetry contains a fault")
        release = record["release_time_ns"]
        sample = record["sample_time_ns"]
        if not isinstance(release, int) or not isinstance(sample, int):
            raise AcquisitionError("telemetry clocks must be integer nanoseconds")
        if prior_release is not None and release - prior_release != SAMPLE_PERIOD_NS:
            raise AcquisitionError("release clock is not contiguous 200 Hz")
        if abs(sample - release) > 500_000:
            raise AcquisitionError("sample timing exceeds 0.5 ms")
        if record["applied_duty"] != 0.0 or record["applied_bridge"] != "standby":
            raise AcquisitionError("dry-run telemetry contains motor output")
        prior_release = release


def phase_quality_report(
    records: list[dict[str, Any]], decisions: list[dict[str, Any]], plan: dict[str, Any]
) -> dict[str, Any]:
    """Summarize timing, missingness, planned actions, voltage strata, and role."""
    validate_records(records, plan)
    timing_errors = sorted(
        abs(item["sample_time_ns"] - item["release_time_ns"]) for item in records
    )
    rank = max(0, (99 * len(timing_errors) + 99) // 100 - 1)
    action_records = [item for item in records if item["block_id"] != "settling"]
    selected_ids = [item["selected_block_id"] for item in decisions]
    if [item["block_id"] for item in action_records] != selected_ids:
        raise AcquisitionError(
            "telemetry action order differs from scheduler decisions"
        )
    if len(set(selected_ids)) != len(selected_ids):
        raise AcquisitionError("scheduler repeated an action block")
    return {
        "record_count": len(records),
        "missing_required_slot_fraction": 0.0,
        "p99_absolute_sample_release_error_ns_nearest_rank": timing_errors[rank],
        "selected_action_count": len(selected_ids),
        "occupied_voltage_strata": sorted(
            {item["selected_stratum"] for item in decisions}
        ),
        "split_role": (
            "development"
            if records[0]["group_id"] == "s002-motor-development-01"
            else "fit"
        ),
        "output_disabled": True,
    }


def validate_campaign(
    detached: list[dict[str, Any]],
    restrained: list[dict[str, Any]],
    plan: dict[str, Any],
) -> None:
    """Require one detached and restrained phase for every frozen logical group."""
    expected = {item["group_id"] for item in plan["groups"]}
    detached_groups = {item["group_id"] for item in detached}
    restrained_groups = {item["group_id"] for item in restrained}
    if detached_groups != expected or restrained_groups != expected:
        raise AcquisitionError("campaign does not assemble both phases for every group")
    if any(
        item["calibration_instance_id"] == detached[0]["calibration_instance_id"]
        for item in restrained
    ):
        raise AcquisitionError("restrained phases reused detached calibration instance")


def preflight(
    plan: dict[str, Any],
    recipe: dict[str, Any],
    batch_id: str,
    calibration_profile: Path | None = None,
    physical_profile: Path | None = None,
) -> dict[str, Any]:
    """Report run-time bindings without granting or attempting hardware authority."""
    validate_plan_recipe(plan, recipe)
    _batch(plan, batch_id)
    profile_paths = [calibration_profile, physical_profile]
    profiles_present = all(
        path is not None and path.is_file() for path in profile_paths
    )
    return {
        "batch_id": batch_id,
        "plan_sha256": EXPECTED_PLAN_CONTRACT_SHA256,
        "recipe_sha256": recipe["_source_sha256"],
        "output_disabled": True,
        "profiles_present": profiles_present,
        "hardware_authorized": False,
        "powered_ready": False,
        "reason": "WS04 dry run never grants powered authority",
    }


def _write_dry_phase(
    plan: dict[str, Any],
    recipe: dict[str, Any],
    root: Path,
    batch: dict[str, Any],
    group_id: str,
    phase_index: int,
    execution_index: int,
    attempt_number: int,
    previous: dict[str, Any] | None,
    predecessor_attempt_id: str | None,
    retry_reason: str | None,
) -> dict[str, Any]:
    """Create one closed dry phase with fresh process, lease, state, and evidence."""
    phase_directory = root / f"phase-{execution_index:02d}"
    phase_directory.mkdir()
    traces = [
        [7.8] * 200 for _ in construct_phase_blocks(plan, group_id, batch["phase"])
    ]
    decisions, _remaining = schedule_phase(plan, batch["batch_id"], group_id, traces)
    records = _dry_records(
        plan,
        recipe,
        batch,
        group_id,
        execution_index,
        attempt_number,
        decisions,
    )
    raw_path = phase_directory / "raw-telemetry.jsonl"
    decisions_path = phase_directory / "scheduler-decisions.jsonl"
    ledger_path = phase_directory / "phase-separation-ledger.json"
    _write_jsonl_atomic(raw_path, records)
    _write_jsonl_atomic(decisions_path, decisions)
    ledger = {
        "phase_index": phase_index,
        "zero_output_s": 10.0,
        "settled_window_s": 2.0,
        "maximum_abs_arm_rate_rad_s": 0.0,
        "safe_disarmed_verified": True,
        "lease_revoked": True,
        "process_exited": True,
        "fresh_state_token": f"state-{attempt_number:02d}-{execution_index:02d}",
    }
    _write_json_atomic(ledger_path, ledger)
    logical_root = f"results/s002-acquisition/{_attempt_id(batch['batch_id'], attempt_number)}/{group_id}"
    files = [
        _file_item("raw-telemetry", raw_path, f"{logical_root}/raw-telemetry.jsonl"),
        _file_item(
            "scheduler-decisions",
            decisions_path,
            f"{logical_root}/scheduler-decisions.jsonl",
        ),
        _file_item(
            "phase-separation-ledger",
            ledger_path,
            f"{logical_root}/phase-separation-ledger.json",
        ),
    ]
    group = next(item for item in plan["groups"] if item["group_id"] == group_id)
    process_id = (
        f"dry-process-{batch['phase']}-{attempt_number:02d}-{execution_index:02d}"
    )
    lease_generation = attempt_number * 100 + execution_index + 1
    separation = {
        "previous_manifest_sha256": canonical_sha256(previous) if previous else None,
        "previous_process_instance_id": previous["identities"]["process_instance_id"]
        if previous
        else None,
        "previous_lease_generation": previous["identities"]["lease_generation"]
        if previous
        else None,
        "previous_log_sha256": next(
            (
                item["sha256"]
                for item in previous["files"]
                if item["role"] == "raw-telemetry"
            ),
            None,
        )
        if previous
        else None,
        "safe_disarmed_verified": True,
        "previous_process_exited": True,
        "fresh_process_verified": True,
        "fresh_lease_verified": True,
        "state_reset_verified": True,
    }
    identities = recipe["dry_run_identities"]
    manifest = {
        "schema_version": 1,
        "manifest_id": f"{_attempt_id(batch['batch_id'], attempt_number)}-{group_id}",
        "status": "complete",
        "batch_attempt_id": _attempt_id(batch["batch_id"], attempt_number),
        "batch_id": batch["batch_id"],
        "group_id": group_id,
        "split_role": group["split_role"],
        "phase": batch["phase"],
        "phase_index": phase_index,
        "plant_scope": batch["plant_scope"],
        "calibration_instance_id": (
            "dry-arm-instance"
            if batch["phase"] == "detached"
            else "dry-post-attachment-instance"
        ),
        "identities": {
            "hardware_unit_id": identities["hardware_unit_id"],
            "repository_commit": identities["repository_commit"],
            "native_binary_sha256": identities["native_binary_sha256"],
            "experiment_spec_id": plan["plan_id"],
            "plan_sha256": EXPECTED_PLAN_CONTRACT_SHA256,
            "controller_or_recipe_config_sha256": recipe["_source_sha256"],
            "calibration_profile_id": identities["calibration_profile_id"],
            "physical_parameter_profile_id": identities[
                "physical_parameter_profile_id"
            ],
            "process_instance_id": process_id,
            "lease_generation": lease_generation,
        },
        "files": files,
        "record_fields": copy.deepcopy(plan["required_record_fields"]),
        "scheduler_decision_log": {
            "path": files[1]["path"],
            "sha256": files[1]["sha256"],
            "record_count": len(decisions),
            "fields": copy.deepcopy(plan["voltage_scheduler"]["decision_log_fields"]),
        },
        "separation_evidence": separation,
        "timing": {
            "sample_period_s": 0.005,
            "release_clock": "CLOCK_MONOTONIC",
            "sample_clock": "CLOCK_MONOTONIC",
            "started_monotonic_ns": records[0]["release_time_ns"],
            "ended_monotonic_ns": records[-1]["release_time_ns"],
        },
        "termination": {
            "cause": "complete",
            "safe_output_verified": True,
            "lease_revoked": True,
            "process_exited": True,
        },
        "lineage": {
            "predecessor_attempt_id": predecessor_attempt_id,
            "source_record_start": 0,
            "source_record_end": len(records) - 1,
            "retry_reason": retry_reason,
        },
    }
    validate_manifest(manifest, plan)
    _write_yaml_atomic(phase_directory / "manifest.yaml", manifest)
    return manifest


def _dry_records(
    plan: dict[str, Any],
    recipe: dict[str, Any],
    batch: dict[str, Any],
    group_id: str,
    execution_index: int,
    attempt_number: int,
    decisions: list[dict[str, Any]],
) -> list[dict[str, Any]]:
    """Emit contiguous 200 Hz settling plus one safe record per planned action."""
    identities = recipe["dry_run_identities"]
    backend = NoOutputBackend()
    applied_duty, applied_bridge = backend.apply(0.0, "standby")
    process_id = (
        f"dry-process-{batch['phase']}-{attempt_number:02d}-{execution_index:02d}"
    )
    records: list[dict[str, Any]] = []
    block_ids = ["settling"] * 2000 + [item["selected_block_id"] for item in decisions]
    for tick, block_id in enumerate(block_ids):
        # Twenty seconds leaves a non-overlap margin around the 10.24 s synthetic
        # phase while keeping the complete batch far below its frozen deadline.
        release = (execution_index * 20_000_000_000) + tick * SAMPLE_PERIOD_NS
        records.append(
            {
                "arm_encoder_count": 0,
                "pendulum_adc_count": 0,
                "battery_voltage_v": 7.8,
                "raw_validity": True,
                "faults": 0,
                "applied_duty": applied_duty,
                "applied_bridge": applied_bridge,
                "arm_position_rad": 0.0,
                "pendulum_position_rad": 0.0,
                "arm_velocity_rad_s": 0.0,
                "pendulum_velocity_rad_s": 0.0,
                "state_validity": True,
                "release_time_ns": release,
                "sample_time_ns": release,
                "batch_attempt_id": _attempt_id(batch["batch_id"], attempt_number),
                "batch_id": batch["batch_id"],
                "group_id": group_id,
                "phase": batch["phase"],
                "block_id": block_id,
                "hardware_unit_id": identities["hardware_unit_id"],
                "repository_commit": identities["repository_commit"],
                "native_binary_sha256": identities["native_binary_sha256"],
                "experiment_spec_id": plan["plan_id"],
                "calibration_profile_id": identities["calibration_profile_id"],
                "calibration_instance_id": "dry-arm-instance"
                if batch["phase"] == "detached"
                else "dry-post-attachment-instance",
                "physical_parameter_profile_id": identities[
                    "physical_parameter_profile_id"
                ],
                "controller_or_recipe_config_sha256": recipe["_source_sha256"],
                "process_instance_id": process_id,
                "lease_generation": attempt_number * 100 + execution_index + 1,
            }
        )
    return records


def _batch(plan: dict[str, Any], batch_id: str) -> dict[str, Any]:
    """Return one exact batch or reject an unknown identifier."""
    try:
        return next(item for item in plan["batches"] if item["batch_id"] == batch_id)
    except StopIteration as error:
        raise AcquisitionError(f"unknown batch: {batch_id}") from error


def _attempt_id(batch_id: str, attempt_number: int) -> str:
    """Create the schema-bound immutable batch-attempt identity."""
    if not 1 <= attempt_number <= 99:
        raise AcquisitionError("attempt number must be in 1..99")
    return f"{batch_id}-attempt-{attempt_number:02d}"


def _file_sha256(path: Path) -> str:
    """Hash exact retained bytes without newline or serialization normalization."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _file_item(role: str, path: Path, logical_path: str) -> dict[str, Any]:
    """Describe one closed immutable evidence file for the phase manifest."""
    return {
        "role": role,
        "path": logical_path,
        "sha256": _file_sha256(path),
        "size_bytes": path.stat().st_size,
        "closed": True,
    }


def _load_jsonl(path: Path) -> list[dict[str, Any]]:
    """Load JSON Lines while rejecting non-object records and blank evidence."""
    records = []
    for line in path.read_text(encoding="utf-8").splitlines():
        record = json.loads(line)
        if not isinstance(record, dict):
            raise AcquisitionError(f"non-object JSONL record: {path.name}")
        records.append(record)
    return records


def _write_jsonl_atomic(path: Path, records: Iterable[dict[str, Any]]) -> None:
    """Publish JSON Lines only after a complete sibling temporary file is closed."""
    temporary = path.with_suffix(path.suffix + ".partial")
    with temporary.open("x", encoding="utf-8") as stream:
        for record in records:
            stream.write(json.dumps(record, sort_keys=True, separators=(",", ":")))
            stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def _write_json_atomic(path: Path, document: dict[str, Any]) -> None:
    """Publish one compact JSON document through an fsynced atomic replacement."""
    temporary = path.with_suffix(path.suffix + ".partial")
    with temporary.open("x", encoding="utf-8") as stream:
        json.dump(document, stream, sort_keys=True, separators=(",", ":"))
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def _write_yaml_atomic(path: Path, document: dict[str, Any]) -> None:
    """Publish readable metadata without exposing a partially written YAML file."""
    temporary = path.with_suffix(path.suffix + ".partial")
    with temporary.open("x", encoding="utf-8") as stream:
        yaml.safe_dump(document, stream, sort_keys=False)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def _parse_arguments(argv: list[str] | None) -> argparse.Namespace:
    """Parse WS04 commands without offering a powered execution subcommand."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recipe", type=Path, default=DEFAULT_RECIPE_PATH)
    subparsers = parser.add_subparsers(dest="command", required=True)
    dry = subparsers.add_parser("dry-run")
    dry.add_argument("--plan", type=Path, default=DEFAULT_PLAN_PATH)
    dry.add_argument("--all-batches", action="store_true")
    dry.add_argument(
        "--batch", choices=("s006-detached-batch", "s006-restrained-batch")
    )
    dry.add_argument("--output", type=Path, default=ROOT / "build/s006-dry-run")
    preflight_parser = subparsers.add_parser("preflight")
    preflight_parser.add_argument("--plan", type=Path, default=DEFAULT_PLAN_PATH)
    preflight_parser.add_argument("--batch", required=True)
    validation = subparsers.add_parser("validate-bundle")
    validation.add_argument("--plan", type=Path, default=DEFAULT_PLAN_PATH)
    validation.add_argument("--batch", type=Path, required=True)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """Execute only preflight, output-disabled dry run, or evidence validation."""
    arguments = _parse_arguments(argv)
    plan = load_mapping(arguments.plan)
    recipe = load_recipe(arguments.recipe)
    if arguments.command == "preflight":
        print(yaml.safe_dump(preflight(plan, recipe, arguments.batch), sort_keys=False))
        return 0
    if arguments.command == "validate-bundle":
        manifests = validate_batch_bundle(arguments.batch, plan)
        print(
            f"VALID batch={arguments.batch} phases={len(manifests)} output_disabled=true"
        )
        return 0
    if arguments.all_batches == bool(arguments.batch):
        raise AcquisitionError("choose exactly one of --all-batches or --batch")
    batches = (
        [item["batch_id"] for item in plan["batches"]]
        if arguments.all_batches
        else [arguments.batch]
    )
    outputs = []
    for batch_id in batches:
        kwargs = {}
        if batch_id == "s006-restrained-batch":
            kwargs = {
                "expected_reference_count": 1000,
                "observed_reference_count": 1000,
            }
        outputs.append(
            run_dry_batch(plan, recipe, arguments.output, batch_id, **kwargs)
        )
    for output in outputs:
        print(f"DRY_RUN_COMPLETE output={output} motor_output=structurally-disabled")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
