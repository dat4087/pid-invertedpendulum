"""Measure steady-state oscillations in powered upright-balance telemetry.

The powered hybrid logs contain several runtime phases.  This module deliberately
uses only valid BALANCE records, removes a linear trend from each signal, and
reports the strongest spectral component above a low-frequency cutoff.  The
trend removal keeps slow arm drift from leaking into the pendulum wobble
measurement; it does not modify or rewrite the source telemetry.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

# Values are part of the versioned runtime telemetry contract.  Keeping the
# numeric value local also lets this read-only tool inspect logs without loading
# the native controller extension.
BALANCE_PHASE = 5


@dataclass(frozen=True)
class SignalSpectrum:
    """Compact oscillation summary for one logged signal."""

    rms: float
    dominant_frequency_hz: float
    dominant_amplitude: float


def dominant_spectrum(
    time_s: np.ndarray,
    values: np.ndarray,
    minimum_frequency_hz: float = 0.15,
) -> SignalSpectrum:
    """Return detrended RMS and the strongest Hann-windowed FFT component."""
    if len(time_s) < 4 or len(time_s) != len(values):
        raise ValueError("spectrum requires at least four paired samples")
    sample_period_s = float(np.median(np.diff(time_s)))
    if not math.isfinite(sample_period_s) or sample_period_s <= 0.0:
        raise ValueError("sample times must be strictly increasing")

    # Closed-loop arm position can drift slowly.  A least-squares line removes
    # that nonperiodic component before measuring the repetitive balance motion.
    trend = np.polyval(np.polyfit(time_s, values, 1), time_s)
    residual = values - trend
    window = np.hanning(len(residual))
    frequencies = np.fft.rfftfreq(len(residual), sample_period_s)
    magnitudes = np.abs(np.fft.rfft(residual * window))
    magnitudes[frequencies < minimum_frequency_hz] = 0.0
    peak_index = int(np.argmax(magnitudes))
    # Correct approximately for the coherent gain of the Hann window.  The
    # amplitude is diagnostic; RMS and frequency are the primary comparisons.
    amplitude = 2.0 * magnitudes[peak_index] / float(np.sum(window))
    return SignalSpectrum(
        rms=float(np.sqrt(np.mean(residual**2))),
        dominant_frequency_hz=float(frequencies[peak_index]),
        dominant_amplitude=float(amplitude),
    )


def analyze_log(path: Path, window_s: float = 10.0) -> dict[str, object]:
    """Analyze the final ``window_s`` seconds of valid BALANCE telemetry."""
    records = []
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            record = json.loads(line)
            if (
                record.get("type") == "telemetry"
                and record.get("controller_phase") == BALANCE_PHASE
                and record.get("state_validity", 0) != 0
            ):
                records.append(record)
    if len(records) < 4:
        raise ValueError(f"{path} has insufficient valid BALANCE telemetry")

    absolute_time_s = (
        np.asarray([record["release_time_ns"] for record in records], dtype=float)
        * 1.0e-9
    )
    time_s = absolute_time_s - absolute_time_s[0]
    selected = time_s >= max(0.0, float(time_s[-1]) - window_s)
    selected_time_s = time_s[selected]

    fields = [
        "pendulum_position_rad",
        "pendulum_velocity_rad_s",
        "arm_position_rad",
        "arm_velocity_rad_s",
        "applied_duty",
    ]
    # Newer logs expose the signed voltage decomposition used by the local
    # balance controller. Older baseline logs remain valid and simply omit it.
    optional_balance_fields = [
        "balance_arm_position_voltage_v",
        "balance_pendulum_position_voltage_v",
        "balance_arm_velocity_voltage_v",
        "balance_pendulum_velocity_voltage_v",
        "balance_requested_voltage_v",
        "balance_limited_linear_voltage_v",
        "balance_compensation_voltage_v",
    ]
    fields.extend(
        field
        for field in optional_balance_fields
        if all(field in record for record in records)
    )
    signals = {}
    for field in fields:
        values = np.asarray([record[field] for record in records], dtype=float)[
            selected
        ]
        signals[field] = dominant_spectrum(selected_time_s, values).__dict__
    return {
        "source": str(path),
        "balance_duration_s": float(time_s[-1]),
        "analysis_window_s": float(selected_time_s[-1] - selected_time_s[0]),
        "sample_period_s": float(np.median(np.diff(selected_time_s))),
        "signals": signals,
    }


def main() -> None:
    """Write machine-readable summaries for one or more immutable log files."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path)
    parser.add_argument("--window-s", type=float, default=10.0)
    parser.add_argument("--output", type=Path)
    arguments = parser.parse_args()
    report = {
        "analysis": "powered-upright-balance-spectrum-v1",
        "logs": [analyze_log(path, arguments.window_s) for path in arguments.logs],
    }
    rendered = json.dumps(report, indent=2) + "\n"
    if arguments.output is None:
        print(rendered, end="")
    else:
        arguments.output.parent.mkdir(parents=True, exist_ok=True)
        arguments.output.write_text(rendered, encoding="utf-8")


if __name__ == "__main__":
    main()
