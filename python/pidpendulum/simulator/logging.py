"""Versioned deterministic simulation bundle writer.

``records.jsonl`` is canonical for this initial phase. Contract-bearing values
are stored as their explicit little-endian wire bytes in hex, preventing JSON
number handling from redefining field widths or enum values. Human-readable
truth and model values remain ordinary JSON numbers. The manifest hashes both
configuration and the exact record bytes.
"""

import dataclasses
import hashlib
import json
import platform
import subprocess

from pidpendulum.contracts import CONTRACT_SCHEMA_VERSION


def _canonical_bytes(value):
    """Use stable key ordering and separators for content-addressed data."""
    return json.dumps(value, sort_keys=True, separators=(",", ":")).encode()


def _git_commit():
    """Record provenance without making execution depend on being inside Git."""
    result = subprocess.run(
        ["git", "rev-parse", "HEAD"],
        check=False,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
    )
    return result.stdout.strip() if result.returncode == 0 else "unknown"


def _record_dict(record):
    """Convert one release snapshot without losing shared-contract encoding."""
    return {
        "tick": record.tick,
        "release_time_ns": record.release_time_ns,
        "raw_sample_wire": record.raw_sample.to_wire().hex(),
        "applied_action_wire": record.applied_action.to_wire().hex(),
        "requested_action_wire": record.requested_action.to_wire().hex(),
        "estimated_state_wire": record.estimated_state.to_wire().hex(),
        "true_state": dataclasses.asdict(record.true_state),
        "motor_voltage_v": record.motor_voltage_v,
        "motor_current_a": record.motor_current_a,
        "motor_current_limit_exceeded": record.motor_current_limit_exceeded,
        "motor_torque_n_m": record.motor_torque_n_m,
        "energy_j": record.energy_j,
    }


def write_bundle(output_directory, result, backend):
    """Create a new canonical bundle and refuse to overwrite an existing one.

    The records hash is reproducible for identical inputs and software. The
    complete manifest also contains platform and Git provenance, so manifests
    from different machines need not be byte-identical even when record hashes
    match. File writes occur after simulation, never in a real-time loop.
    """
    output_directory.mkdir(parents=True, exist_ok=False)
    records_path = output_directory / "records.jsonl"
    digest = hashlib.sha256()
    with records_path.open("wb") as stream:
        for record in result.records:
            line = _canonical_bytes(_record_dict(record)) + b"\n"
            stream.write(line)
            digest.update(line)
    # Expand the actual parameter objects into the manifest. Referring only to
    # profile names would make old runs ambiguous after a profile is edited.
    configuration = {
        "simulation": dataclasses.asdict(result.config),
        "mechanics": dataclasses.asdict(backend.plant.parameters),
        "motor": dataclasses.asdict(backend.motor.parameters),
        "sensors": dataclasses.asdict(backend.sensors.parameters),
        "integration_step_s": backend.integration_step_s,
        "controller_id": result.controller_id,
    }
    manifest = {
        "manifest_schema_version": 1,
        "contract_schema_version": CONTRACT_SCHEMA_VERSION,
        "git_commit": _git_commit(),
        "platform": platform.platform(),
        "random_seed": result.config.seed,
        "timebase": "deterministic integer nanoseconds",
        "configuration": configuration,
        "configuration_sha256": hashlib.sha256(
            _canonical_bytes(configuration)
        ).hexdigest(),
        "records": "records.jsonl",
        "records_sha256": digest.hexdigest(),
        "record_count": len(result.records),
    }
    (output_directory / "manifest.json").write_bytes(
        json.dumps(manifest, indent=2, sort_keys=True).encode() + b"\n"
    )
    return manifest
