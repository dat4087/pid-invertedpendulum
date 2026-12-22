"""Validate and summarize paired attached/detached system-ID pulse logs.

The installed pendulum potentiometer has a narrow electrical dead zone near
the hanging-down wrap. Samples in that region can jump to arbitrary 12-bit
values. This analysis therefore flags traces containing physically implausible
ADC steps; it never converts those corrupted segments into fabricated angles.
Arm-encoder metrics remain usable in every otherwise complete trace.
"""

import argparse
import csv
import dataclasses
import json
import statistics
from pathlib import Path

ADC_MODULUS = 4096
PENDULUM_COUNTS_PER_DEGREE = 11.7889
RADIANS_PER_ARM_COUNT = 2.0 * 3.141592653589793 / 1080.0
# A 100-count change in one 5 ms sample would be about 17 rad/s. Observed
# dead-zone failures exceed this bound abruptly and often by several hundred.
MAXIMUM_PLAUSIBLE_ADC_STEP = 100


@dataclasses.dataclass(frozen=True)
class PulseMetrics:
    """Measured response and evidence-quality fields for one reviewed pulse."""

    index: int
    duty: float
    duration_ms: int
    peak_arm_counts: float
    peak_arm_speed_rad_s: float
    peak_pendulum_counts: float
    pendulum_adc_artifact: bool
    minimum_battery_v: float
    maximum_battery_v: float


def circular_count_delta(value, reference):
    """Return the shortest signed difference between two 12-bit ADC counts."""
    return (int(value) - int(reference) + ADC_MODULUS // 2) % ADC_MODULUS - (
        ADC_MODULUS // 2
    )


def has_adc_artifact(counts):
    """Detect an impossible adjacent step caused by the potentiometer gap."""
    return any(
        abs(circular_count_delta(current, previous)) > MAXIMUM_PLAUSIBLE_ADC_STEP
        for previous, current in zip(counts, counts[1:])
    )


def analyze_log(path):
    """Validate one zero-drop native log and calculate its response metrics."""
    records = [json.loads(line) for line in Path(path).read_text().splitlines()]
    telemetry = [record for record in records if record.get("type") == "telemetry"]
    if not telemetry or records[-1].get("type") != "summary":
        raise ValueError(f"{path}: incomplete log")
    if int(records[-1].get("dropped_records", -1)) != 0:
        raise ValueError(f"{path}: telemetry records were dropped")
    if any(int(record["faults"]) != 0 for record in telemetry):
        raise ValueError(f"{path}: faulted telemetry")
    drive = [
        offset
        for offset, record in enumerate(telemetry)
        if int(record["applied_bridge"]) == 3
        and abs(float(record["applied_duty"])) > 0.0
    ]
    if not drive:
        raise ValueError(f"{path}: no DRIVE samples")
    first, last = drive[0], drive[-1]
    baseline_records = telemetry[max(0, first - 20) : first]
    if not baseline_records:
        raise ValueError(f"{path}: no pre-drive baseline")
    arm_baseline = statistics.median(
        int(record["arm_count"]) for record in baseline_records
    )
    pendulum_baseline = statistics.median(
        int(record["pendulum_adc"]) for record in baseline_records
    )

    # Include two seconds of coast response, matching the fitted arm model.
    drive_end_ns = int(telemetry[last]["sample_time_ns"])
    response = []
    for record in telemetry[first:]:
        elapsed_s = (int(record["sample_time_ns"]) - drive_end_ns) / 1.0e9
        if elapsed_s > 2.0:
            break
        response.append(record)
    pendulum_counts = [int(record["pendulum_adc"]) for record in response]
    artifact = has_adc_artifact(
        [int(record["pendulum_adc"]) for record in baseline_records] + pendulum_counts
    )
    # The peak pendulum value is meaningful only when the entire selected
    # response is continuity-valid. NaN is serialized explicitly as blank CSV
    # and null JSON by the report writer instead of hiding the rejected trace.
    peak_pendulum = (
        float("nan")
        if artifact
        else max(
            abs(circular_count_delta(value, pendulum_baseline))
            for value in pendulum_counts
        )
    )
    index = int(Path(path).name[:3])
    return PulseMetrics(
        index=index,
        duty=float(telemetry[first]["applied_duty"]),
        duration_ms=len(drive) * 5,
        peak_arm_counts=max(
            abs(int(record["arm_count"]) - arm_baseline) for record in response
        ),
        peak_arm_speed_rad_s=max(
            abs(float(record["arm_velocity_rad_s"])) for record in response
        ),
        peak_pendulum_counts=peak_pendulum,
        pendulum_adc_artifact=artifact,
        minimum_battery_v=min(float(record["battery_v"]) for record in telemetry),
        maximum_battery_v=max(float(record["battery_v"]) for record in telemetry),
    )


def _indexed_logs(directory):
    """Return unique three-digit pulse logs indexed by their plan position."""
    result = {}
    for path in sorted(Path(directory).glob("[0-9][0-9][0-9]-*.jsonl")):
        index = int(path.name[:3])
        if index in result:
            raise ValueError(f"duplicate pulse index {index} in {directory}")
        result[index] = path
    return result


def load_attached_metrics(primary_directory, recovery_directory):
    """Load pulses 1--129 plus the zero-drop pulse-130 recovery evidence."""
    primary = _indexed_logs(primary_directory)
    recovery = _indexed_logs(recovery_directory)
    selected = {index: path for index, path in primary.items() if index < 130}
    if set(selected) != set(range(1, 130)) or set(recovery) != {130}:
        raise ValueError(
            "attached evidence must contain primary 1--129 and recovery 130"
        )
    selected[130] = recovery[130]
    return {index: analyze_log(selected[index]) for index in range(1, 131)}


def load_complete_metrics(directory):
    """Load a conventional complete 130-pulse evidence directory."""
    paths = _indexed_logs(directory)
    if set(paths) != set(range(1, 131)):
        raise ValueError("comparison evidence must contain pulses 1--130")
    return {index: analyze_log(paths[index]) for index in range(1, 131)}


def write_report(output, attached, detached, attached_fit, detached_fit):
    """Write paired per-pulse data and aggregate model/measurement findings."""
    output.mkdir(parents=True, exist_ok=False)
    clean = [item for item in attached.values() if not item.pendulum_adc_artifact]
    arm_ratios = [
        attached[index].peak_arm_counts / detached[index].peak_arm_counts
        for index in range(1, 131)
        if detached[index].peak_arm_counts > 0.0
    ]
    attached_parameters = attached_fit["final_all_data_parameters"]
    detached_parameters = detached_fit["final_all_data_parameters"]
    summary = {
        "schema_version": 1,
        "pulses": 130,
        "primary_pulses": [1, 129],
        "recovery_pulses": [130],
        "median_attached_to_detached_peak_arm_ratio": statistics.median(arm_ratios),
        "maximum_attached_arm_speed_rad_s": max(
            item.peak_arm_speed_rad_s for item in attached.values()
        ),
        "minimum_battery_sample_v": min(
            item.minimum_battery_v for item in attached.values()
        ),
        "maximum_battery_sample_v": max(
            item.maximum_battery_v for item in attached.values()
        ),
        "clean_pendulum_traces": len(clean),
        "dead_zone_artifact_traces": 130 - len(clean),
        "clean_median_peak_pendulum_deg": statistics.median(
            item.peak_pendulum_counts for item in clean
        )
        / PENDULUM_COUNTS_PER_DEGREE,
        "clean_maximum_peak_pendulum_deg": max(
            item.peak_pendulum_counts for item in clean
        )
        / PENDULUM_COUNTS_PER_DEGREE,
        "attached_fit_all_data_rmse_counts": attached_fit["metrics"][
            "all_data_rmse_counts"
        ],
        "attached_fit_holdout_rmse_counts": attached_fit["metrics"][
            "holdout_rmse_counts"
        ],
        "attached_positive_drive_gain_rad_s2_per_v_duty": attached_parameters[
            "positive_gain_rad_s2_per_v_duty"
        ],
        "attached_negative_drive_gain_rad_s2_per_v_duty": attached_parameters[
            "negative_gain_rad_s2_per_v_duty"
        ],
        "detached_positive_drive_gain_rad_s2_per_v_duty": detached_parameters[
            "positive_gain_rad_s2_per_v_duty"
        ],
        "detached_negative_drive_gain_rad_s2_per_v_duty": detached_parameters[
            "negative_gain_rad_s2_per_v_duty"
        ],
    }
    (output / "summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n"
    )
    rows = []
    for index in range(1, 131):
        attached_item = attached[index]
        detached_item = detached[index]
        row = dataclasses.asdict(attached_item)
        if attached_item.pendulum_adc_artifact:
            row["peak_pendulum_counts"] = ""
        row["peak_pendulum_deg"] = (
            ""
            if attached_item.pendulum_adc_artifact
            else attached_item.peak_pendulum_counts / PENDULUM_COUNTS_PER_DEGREE
        )
        row["detached_peak_arm_counts"] = detached_item.peak_arm_counts
        row["attached_to_detached_peak_arm_ratio"] = (
            attached_item.peak_arm_counts / detached_item.peak_arm_counts
        )
        rows.append(row)
    with (output / "per_pulse.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    lines = [
        "# Attached-pendulum system-identification analysis",
        "",
        "Pulses 1--129 use the primary run. Pulse 130 uses its separate zero-drop",
        "recovery log; the original pulse-130 log is retained but excluded.",
        "",
        "| Finding | Value |",
        "| --- | ---: |",
        f"| Median attached/detached peak arm response | {summary['median_attached_to_detached_peak_arm_ratio']:.3f} |",
        f"| Maximum attached arm speed | {summary['maximum_attached_arm_speed_rad_s']:.3f} rad/s |",
        f"| Pendulum traces without dead-zone artifacts | {summary['clean_pendulum_traces']} / 130 |",
        f"| Clean median peak pendulum deflection | {summary['clean_median_peak_pendulum_deg']:.2f} deg |",
        f"| Clean maximum peak pendulum deflection | {summary['clean_maximum_peak_pendulum_deg']:.2f} deg |",
        f"| Attached lumped-model holdout RMSE | {summary['attached_fit_holdout_rmse_counts']:.2f} counts |",
        f"| Attached lumped-model all-data RMSE | {summary['attached_fit_all_data_rmse_counts']:.2f} counts |",
        "",
        "Dead-zone traces are still valid arm-response evidence, but no pendulum",
        "angle extremum is reported for them. The lumped arm fit is an effective",
        "local predictor with the pendulum near down, not a coupled Furuta model.",
    ]
    (output / "report.md").write_text("\n".join(lines) + "\n")
    return summary


def main(argv=None):
    """Run the reproducible paired analysis from explicit evidence paths."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--attached-native", type=Path, required=True)
    parser.add_argument("--pulse-130-recovery-native", type=Path, required=True)
    parser.add_argument("--detached-native", type=Path, required=True)
    parser.add_argument("--attached-fit", type=Path, required=True)
    parser.add_argument("--detached-fit", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    attached = load_attached_metrics(
        arguments.attached_native, arguments.pulse_130_recovery_native
    )
    detached = load_complete_metrics(arguments.detached_native)
    summary = write_report(
        arguments.output,
        attached,
        detached,
        json.loads(arguments.attached_fit.read_text()),
        json.loads(arguments.detached_fit.read_text()),
    )
    print(
        "ANALYSIS_OK clean_pendulum={}/130 arm_ratio={:.3f}".format(
            summary["clean_pendulum_traces"],
            summary["median_attached_to_detached_peak_arm_ratio"],
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
