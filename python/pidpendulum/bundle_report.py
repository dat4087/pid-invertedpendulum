"""Validate and visualize a shared simulation or Blue experiment bundle."""

import argparse
import json
import math
import pathlib

import matplotlib.pyplot as plt

from pidpendulum.contracts import BridgeMode, Validity
from pidpendulum.experiment_bundle import (
    BUNDLE_SCHEMA_VERSION,
    configuration_hash,
    records_hash,
    validate_telemetry_record,
)


def _load_bundle(bundle_directory):
    """Verify manifest hashes and decode every common telemetry envelope."""
    manifest_path = bundle_directory / "manifest.json"
    records_path = bundle_directory / "records.jsonl"
    manifest = json.loads(manifest_path.read_text())
    if manifest.get("bundle_schema_version") != BUNDLE_SCHEMA_VERSION:
        raise ValueError("unsupported bundle schema version")
    if manifest.get("records") != "records.jsonl":
        raise ValueError("manifest records path is incompatible")
    if records_hash(records_path) != manifest.get("records_sha256"):
        raise ValueError("records SHA-256 does not match manifest")
    if configuration_hash(manifest["configuration"]) != manifest.get(
        "configuration_sha256"
    ):
        raise ValueError("configuration SHA-256 does not match manifest")
    records = []
    with records_path.open() as stream:
        for line_number, line in enumerate(stream, 1):
            record = json.loads(line)
            if record.get("type") != "telemetry":
                continue
            try:
                contracts = validate_telemetry_record(
                    record, expected_backend=manifest["backend"]
                )
            except (TypeError, ValueError) as error:
                raise ValueError(f"invalid telemetry line {line_number}") from error
            records.append((record, contracts))
    if len(records) != manifest.get("record_count"):
        raise ValueError("telemetry count does not match manifest")
    if not records:
        raise ValueError("bundle contains no telemetry")
    return manifest, records


def _finite_range(values):
    """Return finite minimum/maximum values or nulls for unavailable channels."""
    finite = [value for value in values if math.isfinite(value)]
    return [min(finite), max(finite)] if finite else [None, None]


def _series(records):
    """Convert decoded contracts into plotting arrays and validity-aware values."""
    first_release = records[0][0]["release_time_ns"]
    result = {
        "time_s": [],
        "battery_v": [],
        "arm_count": [],
        "pendulum_adc": [],
        "arm_position_rad": [],
        "arm_velocity_rad_s": [],
        "requested_duty": [],
        "applied_duty": [],
        "applied_drive": [],
    }
    for record, (raw, state, requested, applied) in records:
        result["time_s"].append((record["release_time_ns"] - first_release) / 1.0e9)
        result["battery_v"].append(
            raw.battery_voltage_v
            if raw.validity & Validity.BATTERY_VOLTAGE
            else math.nan
        )
        result["arm_count"].append(
            raw.arm_encoder_count if raw.validity & Validity.ARM_ENCODER else math.nan
        )
        result["pendulum_adc"].append(
            raw.pendulum_adc_count if raw.validity & Validity.PENDULUM_ADC else math.nan
        )
        result["arm_position_rad"].append(
            state.arm_position_rad
            if state.validity & Validity.ARM_POSITION
            else math.nan
        )
        result["arm_velocity_rad_s"].append(
            state.arm_velocity_rad_s
            if state.validity & Validity.ARM_VELOCITY
            else math.nan
        )
        result["requested_duty"].append(requested.duty)
        result["applied_duty"].append(applied.duty)
        result["applied_drive"].append(applied.bridge_mode == BridgeMode.DRIVE)
    return result


def _plot(series, path, title, limits=None):
    """Render common sensor, estimate, and action channels over one time window."""
    figure, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    time_s = series["time_s"]
    axes[0].plot(time_s, series["battery_v"], color="tab:blue")
    axes[0].set_ylabel("battery (V)")
    arm_line = axes[1].plot(
        time_s, series["arm_count"], label="arm count", color="tab:blue"
    )
    adc_axis = axes[1].twinx()
    adc_line = adc_axis.plot(
        time_s,
        series["pendulum_adc"],
        label="pendulum ADC",
        color="tab:orange",
    )
    axes[1].set_ylabel("arm count", color="tab:blue")
    adc_axis.set_ylabel("pendulum ADC", color="tab:orange")
    axes[1].legend(arm_line + adc_line, ["arm count", "pendulum ADC"], loc="best")
    axes[2].plot(time_s, series["arm_position_rad"], label="arm position")
    axes[2].plot(time_s, series["arm_velocity_rad_s"], label="arm velocity")
    axes[2].set_ylabel("rad / rad s⁻¹")
    axes[2].legend(loc="best")
    axes[3].plot(time_s, series["requested_duty"], label="requested")
    axes[3].plot(time_s, series["applied_duty"], label="applied", linestyle="--")
    axes[3].set_ylabel("duty")
    axes[3].set_xlabel("time since first record (s)")
    axes[3].legend(loc="best")
    if limits is not None:
        axes[3].set_xlim(*limits)
    for axis in axes:
        axis.grid(True, alpha=0.3)
    figure.suptitle(title)
    figure.tight_layout()
    figure.savefig(path, dpi=150)
    plt.close(figure)


def write_bundle_report(bundle_directory, output_directory):
    """Create a new summary/report/plot directory from a validated bundle."""
    manifest, records = _load_bundle(bundle_directory)
    series = _series(records)
    output_directory.mkdir(parents=True, exist_ok=False)
    drive_times = [
        time
        for time, active in zip(series["time_s"], series["applied_drive"])
        if active
    ]
    summary = {
        "report_schema_version": 1,
        "backend": manifest["backend"],
        "record_count": len(records),
        "duration_s": series["time_s"][-1] - series["time_s"][0],
        "battery_range_v": _finite_range(series["battery_v"]),
        "arm_count_range": _finite_range(series["arm_count"]),
        "pendulum_adc_range": _finite_range(series["pendulum_adc"]),
        "maximum_abs_arm_velocity_rad_s": max(
            (
                abs(value)
                for value in series["arm_velocity_rad_s"]
                if math.isfinite(value)
            ),
            default=None,
        ),
        "maximum_abs_requested_duty": max(map(abs, series["requested_duty"])),
        "maximum_abs_applied_duty": max(map(abs, series["applied_duty"])),
        "drive_sample_count": len(drive_times),
        "outcome": manifest["outcome"],
        "records_sha256": manifest["records_sha256"],
    }
    (output_directory / "summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n"
    )
    report_lines = [
        "# Experiment bundle report",
        "",
        f"- Backend: `{summary['backend']}`",
        f"- Records: {summary['record_count']}",
        f"- Duration: {summary['duration_s']:.6f} s",
        f"- Outcome: `{summary['outcome']['status']}`",
        f"- Drive samples: {summary['drive_sample_count']}",
        f"- Maximum applied duty: {summary['maximum_abs_applied_duty']:.6g}",
        f"- Records SHA-256: `{summary['records_sha256']}`",
        "",
    ]
    (output_directory / "report.md").write_text("\n".join(report_lines))
    _plot(series, output_directory / "overview.png", "Experiment overview")
    if drive_times:
        event_limits = (max(0.0, drive_times[0] - 0.25), drive_times[-1] + 0.25)
        _plot(
            series,
            output_directory / "event.png",
            "Actuation event",
            event_limits,
        )
    return summary


def main(argv=None):
    """Parse bundle/report paths and print the validated experiment outcome."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    arguments = parser.parse_args(argv)
    summary = write_bundle_report(arguments.bundle, arguments.output)
    print(
        "OK backend={} records={} outcome={}".format(
            summary["backend"], summary["record_count"], summary["outcome"]["status"]
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
