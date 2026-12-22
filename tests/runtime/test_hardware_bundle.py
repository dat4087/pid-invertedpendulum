"""Cross-language bundle finalization and replay tests for Blue telemetry."""

import hashlib
import json
import pathlib

import jsonschema
from pidpendulum.contracts import Action, BridgeMode, EstimatedState, RawSample
from pidpendulum.hardware_bundle import finalize_blue_bundle
from pidpendulum.simulator.replay import replay_records


def _write_native_fixture(path, dropped_records=0):
    """Write the native writer's three record types with real wire contracts."""
    raw = RawSample(sequence=1, timestamp_ns=5_000_000, battery_voltage_v=7.5)
    state = EstimatedState(sequence=1, timestamp_ns=5_000_000)
    requested = Action(bridge_mode=BridgeMode.DRIVE, duty=0.05)
    applied = Action(bridge_mode=BridgeMode.DRIVE, duty=0.05)
    records = [
        {
            "type": "metadata",
            "log_schema_version": 1,
            "contract_schema_version": 2,
            "recipe_id": "m1-initial-scope-v1",
            "timebase": "CLOCK_MONOTONIC",
        },
        {
            "type": "telemetry",
            "record_schema_version": 1,
            "backend": "blue",
            "tick": 1,
            "release_time_ns": 5_000_000,
            "faults": 0,
            "recipe_complete": 1,
            "recipe_aborted": 0,
            "elapsed_drive_s": 0.1,
            "raw_sample_wire": raw.to_wire().hex(),
            "estimated_state_wire": state.to_wire().hex(),
            "requested_action_wire": requested.to_wire().hex(),
            "applied_action_wire": applied.to_wire().hex(),
        },
        {"type": "summary", "dropped_records": dropped_records},
    ]
    path.write_text("".join(json.dumps(record) + "\n" for record in records))
    return raw, applied


def test_blue_log_finalizes_to_common_hashed_replayable_bundle(tmp_path):
    """Prove Python validates native wire data and emits the shared layout."""
    repository = pathlib.Path(__file__).parents[2]
    raw_log = tmp_path / "native.jsonl"
    expected_raw, expected_action = _write_native_fixture(raw_log)
    output = tmp_path / "bundle"
    manifest = finalize_blue_bundle(
        raw_log,
        output,
        repository / "config/motor_characterization/m1_initial_scope.yaml",
        repository / "config/runtime/blue_dry_run.yaml",
    )
    assert manifest["bundle_schema_version"] == 1
    assert manifest["backend"] == "blue"
    assert manifest["record_count"] == 1
    assert manifest["outcome"]["status"] == "complete"
    assert (
        manifest["records_sha256"]
        == hashlib.sha256((output / "records.jsonl").read_bytes()).hexdigest()
    )
    assert tuple(replay_records(output / "records.jsonl")) == (
        (expected_raw, expected_action),
    )
    schema = json.loads(
        (
            repository / "contracts/schemas/experiment_bundle_manifest.schema.json"
        ).read_text()
    )
    jsonschema.Draft202012Validator(schema).validate(manifest)


def test_blue_bundle_rejects_dropped_native_records(tmp_path):
    """Prevent incomplete hardware evidence from becoming an accepted bundle."""
    repository = pathlib.Path(__file__).parents[2]
    raw_log = tmp_path / "dropped.jsonl"
    _write_native_fixture(raw_log, dropped_records=1)
    try:
        finalize_blue_bundle(
            raw_log,
            tmp_path / "bundle",
            repository / "config/motor_characterization/m1_initial_scope.yaml",
            repository / "config/runtime/blue_dry_run.yaml",
        )
    except ValueError as error:
        assert "dropped" in str(error)
    else:
        raise AssertionError("dropped hardware telemetry was accepted")
