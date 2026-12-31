"""Protect output-disabled S006 A10 planning, custody, and failure behavior.

Every test uses synthetic records under ``tmp_path``.  No fixture imports a motor
backend, opens a device, contacts the Blue, or represents dry-run success as
physical evidence.
"""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest
from pidpendulum.s006_acquisition import (
    AcquisitionError,
    LocalProgressLease,
    NoOutputBackend,
    PartialBatchError,
    block_plan,
    calibration_reference_valid,
    load_recipe,
    no_eligible_disposition,
    phase_quality_report,
    preflight,
    run_dry_batch,
    schedule_phase,
    settled_voltage_stratum,
    validate_batch_bundle,
    validate_campaign,
    validate_plan_recipe,
    validate_records,
)
from pidpendulum.s006_contracts import (
    ContractError,
    construct_phase_blocks,
    load_mapping,
    retry_phase_order,
    validate_manifest_chain,
)

ROOT = Path(__file__).parents[2]
PLAN_PATH = ROOT / "config/experiments/s006_a00_a10.yaml"


@pytest.fixture
def contract() -> tuple[dict, dict]:
    """Return independently parsed frozen plan and structural dry-run recipe."""
    plan = load_mapping(PLAN_PATH)
    recipe = load_recipe()
    validate_plan_recipe(plan, recipe)
    return plan, recipe


def test_recipe_and_backend_make_nonzero_output_unrepresentable(contract):
    """Prevent a powered request from being mistaken for output-disabled success."""
    plan, recipe = contract
    assert recipe["structural_interlocks"]["opens_motor_device"] is False
    assert preflight(plan, recipe, "s006-detached-batch")["powered_ready"] is False
    backend = NoOutputBackend()
    assert backend.apply(0.0, "standby") == (0.0, "standby")
    with pytest.raises(AcquisitionError, match="rejects nonzero"):
        backend.apply(0.01, "drive")


def test_block_plan_has_exact_coverage_and_seeded_priorities(contract):
    """Freeze 48 action combinations and seed-dependent order without drift."""
    plan, _recipe = contract
    generated = block_plan(plan, "s006-detached-batch", "s002-motor-fit-01")
    blocks = generated["blocks"]
    assert len(blocks) == 48
    assert {item["direction"] for item in blocks} == {-1, 1}
    assert {item["absolute_duty"] for item in blocks} == {0.10, 0.25, 0.45, 0.70}
    assert {item["terminal_bridge_mode"] for item in blocks} == {"coast", "brake"}
    assert {item["repetition"] for item in blocks} == {1, 2, 3}
    assert generated == block_plan(plan, "s006-detached-batch", "s002-motor-fit-01")
    changed = copy.deepcopy(plan)
    changed["batches"][0]["seed"] += 1
    assert (
        block_plan(changed, "s006-detached-batch", "s002-motor-fit-01")["priorities"]
        != generated["priorities"]
    )
    traces = [[7.8] * 200 for _ in blocks]
    original_order, _ = schedule_phase(
        plan, "s006-detached-batch", "s002-motor-fit-01", traces
    )
    changed_order, _ = schedule_phase(
        changed, "s006-detached-batch", "s002-motor-fit-01", traces
    )
    assert [item["selected_block_id"] for item in changed_order] != [
        item["selected_block_id"] for item in original_order
    ]


def test_voltage_scheduler_handles_falling_flat_noisy_and_invalid_traces(contract):
    """Exercise measured-voltage hysteresis without inventing missing samples."""
    plan, _recipe = contract
    assert settled_voltage_stratum(plan, [8.20] * 200, None) == (8.20, "high")
    assert settled_voltage_stratum(plan, [7.96] * 200, "high") == (7.96, "high")
    assert settled_voltage_stratum(plan, [7.95] * 200, "high") == (7.95, "nominal")
    noisy = [8.03, 8.07] * 100
    assert settled_voltage_stratum(plan, noisy, "nominal") == (8.05, "high")
    with pytest.raises(AcquisitionError, match="outside safe range"):
        settled_voltage_stratum(plan, [6.99] * 200, "low")
    with pytest.raises(AcquisitionError, match="200 numeric"):
        settled_voltage_stratum(plan, [7.8] * 199, "nominal")


def test_scheduler_is_deterministic_balanced_and_requires_one_trace_per_block(contract):
    """Protect quota state, complete scheduling, and no-input failure behavior."""
    plan, _recipe = contract
    blocks = construct_phase_blocks(plan, "s002-motor-fit-01", "detached")
    traces = [[7.8] * 200 for _ in blocks]
    first, remaining = schedule_phase(
        plan, "s006-detached-batch", "s002-motor-fit-01", traces
    )
    second, _ = schedule_phase(plan, "s006-detached-batch", "s002-motor-fit-01", traces)
    assert first == second
    assert remaining == []
    assert len({item["selected_block_id"] for item in first}) == 48
    assert all(item["selected_stratum"] == "nominal" for item in first)
    assert no_eligible_disposition(plan, []) == "coverage_pending"
    with pytest.raises(AcquisitionError, match="empty eligible"):
        no_eligible_disposition(plan, blocks)
    with pytest.raises(AcquisitionError, match="no measured voltage trace"):
        schedule_phase(plan, "s006-detached-batch", "s002-motor-fit-01", traces[:-1])
    falling = [[8.2] * 200] * 16 + [[7.8] * 200] * 16 + [[7.2] * 200] * 16
    falling_decisions, _ = schedule_phase(
        plan, "s006-detached-batch", "s002-motor-fit-01", falling
    )
    assert {item["selected_stratum"] for item in falling_decisions} == {
        "high",
        "nominal",
        "low",
    }


def test_restrained_phase_requires_fresh_reference_within_tolerance(contract):
    """Block stale post-attachment calibration while detached work remains valid."""
    _plan, recipe = contract
    assert calibration_reference_valid(recipe, "s006-detached-batch", None, None)
    assert not calibration_reference_valid(recipe, "s006-restrained-batch", None, None)
    assert calibration_reference_valid(recipe, "s006-restrained-batch", 3938, 3958)
    assert not calibration_reference_valid(recipe, "s006-restrained-batch", 3938, 3959)


def test_two_complete_dry_batches_validate_and_assemble_six_groups(contract, tmp_path):
    """Prove complete detached/restrained structures and independent phase state."""
    plan, recipe = contract
    detached_path = run_dry_batch(plan, recipe, tmp_path, "s006-detached-batch")
    restrained_path = run_dry_batch(
        plan,
        recipe,
        tmp_path,
        "s006-restrained-batch",
        expected_reference_count=3938,
        observed_reference_count=3938,
    )
    detached = validate_batch_bundle(detached_path, plan)
    restrained = validate_batch_bundle(restrained_path, plan)
    assert len(detached) == len(restrained) == 6
    assert len({item["identities"]["process_instance_id"] for item in detached}) == 6
    assert len({item["identities"]["lease_generation"] for item in detached}) == 6
    validate_campaign(detached, restrained, plan)
    raw = detached_path / "phase-00/raw-telemetry.jsonl"
    records = [json.loads(line) for line in raw.read_text().splitlines()]
    assert len(records) == 2048
    assert all(item["applied_duty"] == 0.0 for item in records)
    assert records[1999]["block_id"] == "settling"
    assert records[2000]["block_id"] != "settling"
    decisions_path = detached_path / "phase-00/scheduler-decisions.jsonl"
    decisions = [json.loads(line) for line in decisions_path.read_text().splitlines()]
    quality = phase_quality_report(records, decisions, plan)
    assert quality == {
        "record_count": 2048,
        "missing_required_slot_fraction": 0.0,
        "p99_absolute_sample_release_error_ns_nearest_rank": 0,
        "selected_action_count": 48,
        "occupied_voltage_strata": ["nominal"],
        "split_role": "fit",
        "output_disabled": True,
    }


def test_bundle_hash_timing_missingness_and_output_mutations_are_rejected(
    contract, tmp_path
):
    """Detect raw mutation and semantic telemetry corruption before custody use."""
    plan, recipe = contract
    bundle = run_dry_batch(plan, recipe, tmp_path, "s006-detached-batch")
    raw_path = bundle / "phase-00/raw-telemetry.jsonl"
    original = raw_path.read_text()
    raw_path.write_text(original + "{}\n")
    with pytest.raises(AcquisitionError, match="hash mismatch"):
        validate_batch_bundle(bundle, plan)

    records = [json.loads(line) for line in original.splitlines()]
    missing_voltage = copy.deepcopy(records)
    missing_voltage[2]["battery_voltage_v"] = None
    with pytest.raises(AcquisitionError, match="voltage is missing"):
        validate_records(missing_voltage, plan)
    invalid_clock = copy.deepcopy(records)
    invalid_clock[2]["release_time_ns"] += 1
    with pytest.raises(AcquisitionError, match="not contiguous"):
        validate_records(invalid_clock, plan)
    unsafe = copy.deepcopy(records)
    unsafe[2]["applied_duty"] = 0.1
    with pytest.raises(AcquisitionError, match="motor output"):
        validate_records(unsafe, plan)
    invalid_sensor = copy.deepcopy(records)
    invalid_sensor[2]["raw_validity"] = False
    with pytest.raises(AcquisitionError, match="invalid state"):
        validate_records(invalid_sensor, plan)
    faulted = copy.deepcopy(records)
    faulted[2]["faults"] = 1
    with pytest.raises(AcquisitionError, match="contains a fault"):
        validate_records(faulted, plan)


def test_atomic_failure_leaves_no_visible_batch(contract, tmp_path, monkeypatch):
    """Ensure a logging failure exposes neither a partial batch nor stale temp data."""
    plan, recipe = contract

    def fail_phase(*_args, **_kwargs):
        """Inject failure before a phase can publish its manifest."""
        raise OSError("injected logging failure")

    monkeypatch.setattr("pidpendulum.s006_acquisition._write_dry_phase", fail_phase)
    with pytest.raises(OSError, match="injected"):
        run_dry_batch(plan, recipe, tmp_path, "s006-detached-batch")
    assert list(tmp_path.iterdir()) == []


def test_abort_stops_later_phases_and_retry_ignores_trajectory_outcome(
    contract, tmp_path
):
    """Retain completed phases while retry membership depends only on terminal status."""
    plan, recipe = contract
    bundle = run_dry_batch(
        plan, recipe, tmp_path, "s006-detached-batch", abort_after_phase=1
    )
    manifests = validate_batch_bundle(bundle, plan)
    assert [item["phase_index"] for item in manifests] == [0, 1]
    statuses = {
        group["group_id"]: (
            "complete" if group["group_id"] == "s002-motor-fit-01" else "not-started"
        )
        for group in plan["groups"]
    }
    order = retry_phase_order(
        plan,
        "s006-detached-batch",
        "s006-detached-batch-attempt-02",
        statuses,
    )
    assert "s002-motor-fit-01" not in order
    assert set(order) == set(statuses) - {"s002-motor-fit-01"}


def test_retry_requires_prior_attempt_links_lineage_and_preserves_completed_phases(
    contract, tmp_path
):
    """Make a retry consume its predecessor without rerunning completed groups."""
    plan, recipe = contract
    first = run_dry_batch(
        plan, recipe, tmp_path, "s006-detached-batch", abort_after_phase=1
    )
    retry = run_dry_batch(
        plan,
        recipe,
        tmp_path,
        "s006-detached-batch",
        attempt_number=2,
        prior_attempt=first,
        retry_reason="operator-abort-replacement",
    )
    first_manifests = validate_batch_bundle(first, plan)
    retry_manifests = validate_batch_bundle(retry, plan, prior_attempt=first)
    completed = {item["group_id"] for item in first_manifests}
    assert completed.isdisjoint({item["group_id"] for item in retry_manifests})
    assert all(
        item["lineage"]["predecessor_attempt_id"] == "s006-detached-batch-attempt-01"
        and item["lineage"]["retry_reason"] == "operator-abort-replacement"
        for item in retry_manifests
    )
    with pytest.raises(AcquisitionError, match="requires prior attempt"):
        run_dry_batch(
            plan, recipe, tmp_path / "unlinked", "s006-detached-batch", attempt_number=2
        )
    with pytest.raises(AcquisitionError, match="another batch or attempt"):
        run_dry_batch(
            plan,
            recipe,
            tmp_path / "cross-batch",
            "s006-restrained-batch",
            attempt_number=2,
            prior_attempt=first,
            retry_reason="invalid-cross-batch",
            expected_reference_count=1000,
            observed_reference_count=1000,
        )


def test_unexpected_mid_batch_failure_retains_completed_phase_evidence(
    contract, tmp_path, monkeypatch
):
    """Preserve immutable completed phases when a later logging operation fails."""
    plan, recipe = contract
    import pidpendulum.s006_acquisition as acquisition

    original = acquisition._write_dry_phase
    calls = 0

    def fail_third_phase(*args, **kwargs):
        """Allow two closed phases, then inject an unexpected logging failure."""
        nonlocal calls
        calls += 1
        if calls == 3:
            raise OSError("injected mid-batch failure")
        return original(*args, **kwargs)

    monkeypatch.setattr(acquisition, "_write_dry_phase", fail_third_phase)
    with pytest.raises(PartialBatchError) as raised:
        run_dry_batch(plan, recipe, tmp_path, "s006-detached-batch")
    partial = raised.value.path
    manifests = validate_batch_bundle(partial, plan)
    assert [item["phase_index"] for item in manifests] == [0, 1]
    index = load_mapping(partial / "batch-index.yaml")
    assert index["failure"]["cause"] == "logging_failed"
    assert index["failure"]["completed_phase_count"] == 2
    assert index["phase_statuses"]["s002-motor-fit-02"] == "failed"


def test_manifest_chain_rejects_reused_process_lease_and_substituted_predecessor(
    contract, tmp_path
):
    """Prove fresh lifecycle identities and actual predecessor hashes are mandatory."""
    plan, recipe = contract
    path = run_dry_batch(plan, recipe, tmp_path, "s006-detached-batch")
    manifests = validate_batch_bundle(path, plan)
    reused_process = copy.deepcopy(manifests)
    reused_process[1]["identities"]["process_instance_id"] = reused_process[0][
        "identities"
    ]["process_instance_id"]
    with pytest.raises(ContractError, match="process instance was reused"):
        validate_manifest_chain(reused_process, plan)
    reused_lease = copy.deepcopy(manifests)
    reused_lease[1]["identities"]["lease_generation"] = reused_lease[0]["identities"][
        "lease_generation"
    ]
    with pytest.raises(ContractError, match="lease generation was reused"):
        validate_manifest_chain(reused_lease, plan)
    substituted = copy.deepcopy(manifests)
    substituted[1]["separation_evidence"]["previous_manifest_sha256"] = "f" * 64
    with pytest.raises(ContractError, match="manifest hash differs"):
        validate_manifest_chain(substituted, plan)


def test_local_progress_lease_safes_output_when_orchestrator_stalls(contract):
    """Show SSH is irrelevant while loss of the Blue-local orchestrator expires safely."""
    _plan, recipe = contract
    lease = LocalProgressLease(
        recipe["local_supervision"]["lease_duration_s"], generation=1, deadline_s=0.5
    )
    lease.renew(0.1, 1)
    assert lease.check(0.59) == (0.0, "standby")
    assert lease.expired is False
    assert lease.check(0.61) == (0.0, "standby")
    assert lease.expired is True
    with pytest.raises(AcquisitionError, match="expired"):
        lease.renew(0.62, 2)


def test_campaign_rejects_role_phase_or_calibration_assembly_drift(contract, tmp_path):
    """Prevent two shared batches from losing logical-group or calibration custody."""
    plan, recipe = contract
    detached = validate_batch_bundle(
        run_dry_batch(plan, recipe, tmp_path, "s006-detached-batch"), plan
    )
    restrained = validate_batch_bundle(
        run_dry_batch(
            plan,
            recipe,
            tmp_path,
            "s006-restrained-batch",
            expected_reference_count=1000,
            observed_reference_count=1000,
        ),
        plan,
    )
    missing = restrained[:-1]
    with pytest.raises(AcquisitionError, match="both phases"):
        validate_campaign(detached, missing, plan)
    stale = copy.deepcopy(restrained)
    for item in stale:
        item["calibration_instance_id"] = detached[0]["calibration_instance_id"]
    with pytest.raises(AcquisitionError, match="reused detached"):
        validate_campaign(detached, stale, plan)
