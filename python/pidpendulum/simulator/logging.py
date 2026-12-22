"""Versioned deterministic simulation bundle writer.

``records.jsonl`` is canonical for this initial phase. Contract-bearing values
are stored as their explicit little-endian wire bytes in hex, preventing JSON
number handling from redefining field widths or enum values. Human-readable
truth and model values remain ordinary JSON numbers. The manifest hashes both
configuration and the exact record bytes.
"""

import dataclasses

from pidpendulum.contracts import CONTRACT_SCHEMA_VERSION
from pidpendulum.experiment_bundle import (
    RECORD_SCHEMA_VERSION,
    canonical_bytes,
    write_manifest,
)


def _record_dict(record):
    """Convert one release snapshot without losing shared-contract encoding."""
    return {
        "type": "telemetry",
        "record_schema_version": RECORD_SCHEMA_VERSION,
        "backend": "sim",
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


def write_bundle(output_directory, result, backend, extra_configuration=None):
    """Create a new canonical bundle and refuse to overwrite an existing one.

    The records hash is reproducible for identical inputs and software. The
    complete manifest also contains platform and Git provenance, so manifests
    from different machines need not be byte-identical even when record hashes
    match. File writes occur after simulation, never in a real-time loop.
    """
    output_directory.mkdir(parents=True, exist_ok=False)
    records_path = output_directory / "records.jsonl"
    with records_path.open("wb") as stream:
        for record in result.records:
            line = canonical_bytes(_record_dict(record)) + b"\n"
            stream.write(line)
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
    if extra_configuration is not None:
        # Callers may add an expanded recipe or scenario, but may not replace
        # the authoritative simulator/model fields assembled above.
        overlap = configuration.keys() & extra_configuration.keys()
        if overlap:
            raise ValueError(f"duplicate bundle configuration fields: {overlap}")
        configuration.update(extra_configuration)
    return write_manifest(
        output_directory,
        backend="sim",
        configuration=configuration,
        record_count=len(result.records),
        timebase="deterministic integer nanoseconds",
        outcome={"status": "complete"},
        contract_schema_version=CONTRACT_SCHEMA_VERSION,
    )
