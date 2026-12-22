"""Finalize a native Blue JSONL log into the shared experiment bundle format."""

import argparse
import json
import pathlib

from pidpendulum.contracts import CONTRACT_SCHEMA_VERSION
from pidpendulum.experiment_bundle import (
    copy_records,
    validate_telemetry_record,
    write_manifest,
)


def _load_flat_profile(path):
    """Read the strict scalar-only YAML subset used by native Blue profiles."""
    profile = {}
    with path.open() as stream:
        for line_number, line in enumerate(stream, 1):
            content = line.strip()
            if not content or content.startswith("#"):
                continue
            if content.count(":") != 1:
                raise ValueError(f"invalid flat profile line {line_number}")
            key, text = (part.strip() for part in content.split(":", 1))
            if not key or not text or key in profile:
                raise ValueError(f"invalid flat profile field on line {line_number}")
            if text == "true":
                value = True
            elif text == "false":
                value = False
            else:
                try:
                    value = int(text)
                except ValueError:
                    try:
                        value = float(text)
                    except ValueError:
                        value = text
            profile[key] = value
    return profile


def finalize_blue_bundle(raw_log, output_directory, recipe_path, runtime_path):
    """Validate native records and create a new hashed, replayable bundle.

    The raw native file is copied byte-for-byte so its digest remains meaningful.
    The destination must not exist, and malformed metadata, summary, backend, or
    wire contracts abort finalization without modifying the source evidence.
    """
    metadata = None
    summary = None
    final_telemetry = None
    telemetry_count = 0
    with raw_log.open() as stream:
        for line_number, line in enumerate(stream, 1):
            try:
                record = json.loads(line)
            except json.JSONDecodeError as error:
                raise ValueError(f"invalid JSON on line {line_number}") from error
            record_type = record.get("type")
            if record_type == "metadata":
                if metadata is not None or telemetry_count or summary is not None:
                    raise ValueError("metadata must be the first unique record")
                metadata = record
            elif record_type == "telemetry":
                if metadata is None or summary is not None:
                    raise ValueError("telemetry appears outside metadata/summary")
                validate_telemetry_record(record, expected_backend="blue")
                telemetry_count += 1
                final_telemetry = record
            elif record_type == "summary":
                if metadata is None or summary is not None:
                    raise ValueError("summary must be the final unique record")
                summary = record
            else:
                raise ValueError(f"unknown record type on line {line_number}")
    if metadata is None or summary is None or final_telemetry is None:
        raise ValueError("native log is incomplete")
    if metadata.get("contract_schema_version") != CONTRACT_SCHEMA_VERSION:
        raise ValueError("native log contract version is incompatible")
    if summary.get("dropped_records") != 0:
        raise ValueError("native log dropped telemetry records")

    recipe = _load_flat_profile(recipe_path)
    runtime = _load_flat_profile(runtime_path)
    if metadata.get("recipe_id") != recipe.get("recipe_id"):
        raise ValueError("native log recipe identity does not match configuration")

    output_directory.mkdir(parents=True, exist_ok=False)
    copy_records(raw_log, output_directory / "records.jsonl")
    configuration = {"recipe": recipe, "runtime": runtime}
    outcome = {
        "status": (
            "aborted"
            if final_telemetry["recipe_aborted"]
            else "complete"
            if final_telemetry["recipe_complete"]
            else "incomplete"
        ),
        "faults": final_telemetry["faults"],
        "elapsed_drive_s": final_telemetry["elapsed_drive_s"],
        "dropped_records": summary["dropped_records"],
    }
    return write_manifest(
        output_directory,
        backend="blue",
        configuration=configuration,
        record_count=telemetry_count,
        timebase=metadata["timebase"],
        outcome=outcome,
        contract_schema_version=CONTRACT_SCHEMA_VERSION,
    )


def main(argv=None):
    """Parse paths, finalize one Blue bundle, and print its records digest."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw-log", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--recipe", type=pathlib.Path, required=True)
    parser.add_argument("--runtime", type=pathlib.Path, required=True)
    arguments = parser.parse_args(argv)
    manifest = finalize_blue_bundle(
        arguments.raw_log,
        arguments.output,
        arguments.recipe,
        arguments.runtime,
    )
    print(
        "OK backend=blue records={} sha256={}".format(
            manifest["record_count"], manifest["records_sha256"]
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
