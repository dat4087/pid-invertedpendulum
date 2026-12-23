"""Analyze read-only PEN-009 pendulum ADC gap captures.

The floating wiper may produce either rail or arbitrary intermediate counts.
Consequently, raw ADC values alone cannot label every sample inside the gap:
zero and full scale are also legitimate track endpoints. This analysis reports
large discontinuity bursts as directly observed lower bounds on corruption,
while preserving the raw trace for later angle/video alignment needed to infer
complete gap residence time.
"""

from __future__ import annotations

import argparse
import json
import pathlib

import numpy as np


def load_pen009_capture(path):
    """Load and strictly validate the ordered native JSON-lines capture."""
    records = [
        json.loads(line)
        for line in pathlib.Path(path).read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    if not records:
        raise ValueError("PEN-009 capture is empty")
    required = {
        "type",
        "sequence",
        "scheduled_ns",
        "acquired_ns",
        "arm_count",
        "pendulum_adc",
        "battery_v",
    }
    for index, record in enumerate(records):
        if set(record) != required or record["type"] != "pen009_sample":
            raise ValueError(f"invalid PEN-009 record at index {index}")
        if record["sequence"] != index + 1:
            raise ValueError("PEN-009 sequence is not contiguous")
        if not 0 <= record["pendulum_adc"] <= 4095:
            raise ValueError("PEN-009 ADC count lies outside 12-bit range")
    acquired = np.asarray([record["acquired_ns"] for record in records])
    if np.any(np.diff(acquired) <= 0):
        raise ValueError("PEN-009 acquisition timestamps must increase")
    return records


def analyze_pen009_capture(
    records, jump_threshold_counts=1000, burst_join_interval_s=0.15
):
    """Return timing, range, and directly observed discontinuity-burst metrics."""
    adc = np.asarray([record["pendulum_adc"] for record in records])
    arm = np.asarray([record["arm_count"] for record in records])
    acquired_ns = np.asarray([record["acquired_ns"] for record in records])
    scheduled_ns = np.asarray([record["scheduled_ns"] for record in records])
    elapsed_s = (acquired_ns - acquired_ns[0]) * 1e-9
    intervals_ms = np.diff(acquired_ns) * 1e-6
    lateness_ms = (acquired_ns - scheduled_ns) * 1e-6
    differences = np.diff(adc)
    jump_indices = np.flatnonzero(np.abs(differences) > jump_threshold_counts)
    groups = []
    if len(jump_indices):
        split_at = np.flatnonzero(
            np.diff(elapsed_s[jump_indices]) > burst_join_interval_s
        )
        groups = np.split(jump_indices, split_at + 1)
    bursts = [
        {
            "start_s": float(elapsed_s[group[0]]),
            "end_s": float(elapsed_s[group[-1] + 1]),
            "observed_span_s": float(elapsed_s[group[-1] + 1] - elapsed_s[group[0]]),
            "large_jump_count": len(group),
            "maximum_jump_counts": int(np.max(np.abs(differences[group]))),
        }
        for group in groups
    ]
    burst_spans = np.asarray([burst["observed_span_s"] for burst in bursts])
    return {
        "schema_version": 1,
        "sample_count": len(records),
        "duration_s": float(elapsed_s[-1]),
        "adc_min_count": int(np.min(adc)),
        "adc_max_count": int(np.max(adc)),
        "arm_min_count": int(np.min(arm)),
        "arm_max_count": int(np.max(arm)),
        "sample_interval_ms": {
            "median": float(np.median(intervals_ms)),
            "p99": float(np.percentile(intervals_ms, 99)),
            "maximum": float(np.max(intervals_ms)),
        },
        "release_lateness_ms": {
            "median": float(np.median(lateness_ms)),
            "p99": float(np.percentile(lateness_ms, 99)),
            "maximum": float(np.max(lateness_ms)),
        },
        "jump_threshold_counts": jump_threshold_counts,
        "large_jump_count": len(jump_indices),
        "discontinuity_burst_count": len(bursts),
        "burst_observed_span_s": (
            {
                "minimum": float(np.min(burst_spans)),
                "median": float(np.median(burst_spans)),
                "maximum": float(np.max(burst_spans)),
            }
            if len(burst_spans)
            else None
        ),
        "bursts": bursts,
        "interpretation": (
            "Discontinuity bursts are observed lower bounds, not complete gap "
            "residence intervals. Endpoint rails are ambiguous without an "
            "independent angle reference or controlled known-speed traversal."
        ),
    }


def write_pen009_report(output_directory, records, summary):
    """Write summary JSON and raw-count/timing visualization."""
    from matplotlib import pyplot as plt

    output = pathlib.Path(output_directory)
    output.mkdir(parents=True, exist_ok=False)
    (output / "summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    acquired_ns = np.asarray([record["acquired_ns"] for record in records])
    time_s = (acquired_ns - acquired_ns[0]) * 1e-9
    adc = np.asarray([record["pendulum_adc"] for record in records])
    intervals_ms = np.diff(acquired_ns) * 1e-6
    figure, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=False)
    axes[0].plot(time_s, adc, linewidth=0.7)
    axes[0].set_ylabel("pendulum ADC count")
    axes[0].set_xlabel("capture time (s)")
    axes[0].set_ylim(-100, 4195)
    axes[0].grid(True)
    axes[1].plot(time_s[1:], intervals_ms, linewidth=0.6)
    axes[1].axhline(5.0, color="black", linestyle="--", linewidth=0.8)
    axes[1].set_ylabel("sample interval (ms)")
    axes[1].set_xlabel("capture time (s)")
    axes[1].grid(True)
    figure.tight_layout()
    figure.savefig(output / "capture.png", dpi=150)
    plt.close(figure)


def main(argv=None):
    """Analyze one capture into a newly created report directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    arguments = parser.parse_args(argv)
    records = load_pen009_capture(arguments.input)
    summary = analyze_pen009_capture(records)
    write_pen009_report(arguments.output, records, summary)
    print(
        f"OK samples={summary['sample_count']} "
        f"bursts={summary['discontinuity_burst_count']} output={arguments.output}"
    )


if __name__ == "__main__":
    main()
