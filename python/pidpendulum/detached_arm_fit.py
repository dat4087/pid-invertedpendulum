"""Fit a lumped detached-arm model from contiguous Blue pulse telemetry.

No motor-current measurement exists in this dataset, so the identifiable model
is deliberately expressed in acceleration units:

``omega_dot = k_dir * duty * Vbus - lambda_drive * omega - c_drive * sign``

during DRIVE, and

``omega_dot = -lambda_coast * omega - c_coast * sign(omega)``

in STANDBY.  ``k_dir`` may differ by direction; the other terms are shared.
These are effective plant parameters, not independent estimates of winding
current, torque constant, efficiency, friction torque, or physical inertia.
"""

import argparse
import csv
import dataclasses
import json
import math
import re
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

RADIANS_PER_COUNT = 2.0 * math.pi / 1080.0
FILENAME = re.compile(r"^(?P<index>[0-9]{3})-.*\.jsonl$")


@dataclasses.dataclass(frozen=True)
class Trace:
    """One pulse trajectory cropped to DRIVE plus informative coast-down."""

    index: int
    block: int
    drive_duty: float
    duration_ms: int
    time_s: np.ndarray
    position_rad: np.ndarray
    duty: np.ndarray
    battery_v: np.ndarray


@dataclasses.dataclass(frozen=True)
class LumpedParameters:
    """Direction-aware drive gain and shared drive/coast loss parameters."""

    positive_gain_rad_s2_per_v_duty: float
    negative_gain_rad_s2_per_v_duty: float
    drive_decay_per_s: float
    positive_drive_coulomb_rad_s2: float
    negative_drive_coulomb_rad_s2: float
    coast_decay_per_s: float
    positive_coast_coulomb_rad_s2: float
    negative_coast_coulomb_rad_s2: float

    @classmethod
    def from_array(cls, values):
        """Convert the optimizer vector without leaking NumPy scalar types."""
        return cls(*(float(value) for value in values))

    def as_array(self):
        """Return the canonical optimizer order."""
        return np.array(dataclasses.astuple(self), dtype=float)


def load_traces(directory, coast_window_s=2.0, stride=2):
    """Validate successful native logs and extract raw-count trajectories."""
    traces = []
    for path in sorted(Path(directory).glob("*.jsonl")):
        match = FILENAME.match(path.name)
        if not match:
            continue
        index = int(match.group("index"))
        records = [json.loads(line) for line in path.read_text().splitlines()]
        telemetry = [record for record in records if record.get("type") == "telemetry"]
        if not telemetry or records[-1].get("type") != "summary":
            raise ValueError(f"{path}: incomplete native log")
        if any(int(record["faults"]) != 0 for record in telemetry):
            raise ValueError(f"{path}: faulted native log")
        drive_indices = [
            offset
            for offset, record in enumerate(telemetry)
            if int(record["applied_bridge"]) == 3
            and abs(float(record["applied_duty"])) > 0.0
        ]
        if not drive_indices:
            raise ValueError(f"{path}: no DRIVE interval")
        first = drive_indices[0]
        last = drive_indices[-1]
        drive_end_ns = int(telemetry[last]["sample_time_ns"])
        stop = last + 1
        while stop < len(telemetry):
            elapsed = (int(telemetry[stop]["sample_time_ns"]) - drive_end_ns) / 1e9
            if elapsed > coast_window_s:
                break
            stop += 1
        selected = telemetry[first:stop:stride]
        start_time = int(selected[0]["sample_time_ns"])
        start_count = int(selected[0]["arm_count"])
        traces.append(
            Trace(
                index=index,
                block=(index - 1) // 26 + 1,
                drive_duty=float(telemetry[first]["applied_duty"]),
                duration_ms=len(drive_indices) * 5,
                time_s=np.array(
                    [
                        (int(record["sample_time_ns"]) - start_time) / 1e9
                        for record in selected
                    ]
                ),
                position_rad=np.array(
                    [
                        (int(record["arm_count"]) - start_count) * RADIANS_PER_COUNT
                        for record in selected
                    ]
                ),
                duty=np.array([float(record["applied_duty"]) for record in selected]),
                battery_v=np.array([float(record["battery_v"]) for record in selected]),
            )
        )
    if len(traces) != 130:
        raise ValueError(f"expected 130 complete traces, found {len(traces)}")
    return tuple(traces)


def _linear_step(position, velocity, forcing, decay, dt_s):
    """Integrate constant ``omega_dot = forcing - decay*omega`` exactly."""
    if decay <= 1.0e-12:
        return (
            position + velocity * dt_s + 0.5 * forcing * dt_s**2,
            velocity + forcing * dt_s,
        )
    steady = forcing / decay
    exponential = math.exp(-decay * dt_s)
    next_velocity = steady + (velocity - steady) * exponential
    next_position = (
        position + steady * dt_s + (velocity - steady) * (1.0 - exponential) / decay
    )
    return next_position, next_velocity


def simulate_trace(trace, parameters):
    """Simulate at measured timestamps with zero initial settled velocity."""
    predicted = np.zeros_like(trace.position_rad)
    position = 0.0
    velocity = 0.0
    for offset in range(len(trace.time_s) - 1):
        dt_s = trace.time_s[offset + 1] - trace.time_s[offset]
        duty = trace.duty[offset]
        if duty != 0.0:
            direction = 1.0 if duty > 0.0 else -1.0
            gain = (
                parameters.positive_gain_rad_s2_per_v_duty
                if direction > 0.0
                else parameters.negative_gain_rad_s2_per_v_duty
            )
            coulomb = (
                parameters.positive_drive_coulomb_rad_s2
                if direction > 0.0
                else parameters.negative_drive_coulomb_rad_s2
            )
            forcing = gain * duty * trace.battery_v[offset] - coulomb * direction
            position, velocity = _linear_step(
                position, velocity, forcing, parameters.drive_decay_per_s, dt_s
            )
        elif velocity != 0.0:
            direction = 1.0 if velocity > 0.0 else -1.0
            coulomb = (
                parameters.positive_coast_coulomb_rad_s2
                if direction > 0.0
                else parameters.negative_coast_coulomb_rad_s2
            )
            forcing = -coulomb * direction
            prior_velocity = velocity
            next_position, next_velocity = _linear_step(
                position, velocity, forcing, parameters.coast_decay_per_s, dt_s
            )
            # Coulomb friction cannot accelerate the resting arm through zero.
            if next_velocity * prior_velocity <= 0.0:
                if coulomb > 0.0:
                    # A short bisection finds the stop time under the same exact
                    # step equation, avoiding an integration-step-dependent snap.
                    lower = 0.0
                    upper = dt_s
                    for _ in range(20):
                        middle = 0.5 * (lower + upper)
                        _, candidate = _linear_step(
                            position,
                            prior_velocity,
                            forcing,
                            parameters.coast_decay_per_s,
                            middle,
                        )
                        if candidate * prior_velocity > 0.0:
                            lower = middle
                        else:
                            upper = middle
                    position, _ = _linear_step(
                        position,
                        prior_velocity,
                        forcing,
                        parameters.coast_decay_per_s,
                        upper,
                    )
                velocity = 0.0
            else:
                position, velocity = next_position, next_velocity
        predicted[offset + 1] = position
    return predicted


def residual_vector(values, traces):
    """Weight each pulse equally so long-duration conditions do not dominate."""
    parameters = LumpedParameters.from_array(values)
    return np.concatenate(
        [
            (simulate_trace(trace, parameters) - trace.position_rad)
            / math.sqrt(len(trace.time_s))
            for trace in traces
        ]
    )


def fit_parameters(traces):
    """Fit bounded positive lumped parameters using robust trajectory loss."""
    initial = LumpedParameters(12.0, 12.0, 5.0, 1.0, 1.0, 3.0, 1.0, 1.0)
    result = least_squares(
        residual_vector,
        initial.as_array(),
        args=(tuple(traces),),
        bounds=(np.zeros(8), np.full(8, 100.0)),
        loss="soft_l1",
        f_scale=0.01,
        max_nfev=500,
    )
    if not result.success:
        raise RuntimeError(f"parameter fit failed: {result.message}")
    return LumpedParameters.from_array(result.x)


def trajectory_rmse_counts(traces, parameters):
    """Return pointwise raw-position RMSE in encoder counts."""
    errors = np.concatenate(
        [simulate_trace(trace, parameters) - trace.position_rad for trace in traces]
    )
    return float(np.sqrt(np.mean(errors**2)) / RADIANS_PER_COUNT)


def current_model_parameters():
    """Reduce maintained motor/arm constants to the same lumped coordinates."""
    inertia = 0.001072867
    viscous = 0.002
    resistance = 3.95 + 0.30
    ratio = 20.0
    constant = 0.0107
    gain = ratio * constant / (resistance * inertia)
    electrical_decay = ratio**2 * constant**2 / (resistance * inertia)
    return LumpedParameters(
        gain,
        gain,
        viscous / inertia + electrical_decay,
        0.0,
        0.0,
        viscous / inertia,
        0.0,
        0.0,
    )


def write_report(output_directory, training, validation, fitted, final):
    """Write machine-readable parameters and a concise comparison report."""
    output_directory.mkdir(parents=True, exist_ok=False)
    baseline = current_model_parameters()
    metrics = {
        "training_rmse_counts": trajectory_rmse_counts(training, fitted),
        "holdout_rmse_counts": trajectory_rmse_counts(validation, fitted),
        "baseline_holdout_rmse_counts": trajectory_rmse_counts(validation, baseline),
        "all_data_rmse_counts": trajectory_rmse_counts(training + validation, final),
    }
    payload = {
        "schema_version": 1,
        "model": "detached-arm-lumped-v1",
        "identifiability": "No current measurement; parameters are lumped ratios.",
        "training_blocks": [1, 2, 3, 4],
        "holdout_block": 5,
        "fitted_training_parameters": dataclasses.asdict(fitted),
        "final_all_data_parameters": dataclasses.asdict(final),
        "current_model_reduction": dataclasses.asdict(baseline),
        "metrics": metrics,
    }
    (output_directory / "fit.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n"
    )
    grouped = {}
    for trace in training + validation:
        key = (trace.drive_duty, trace.duration_ms)
        predicted = simulate_trace(trace, final)
        grouped.setdefault(key, []).append(
            (
                trace.position_rad[-1] / RADIANS_PER_COUNT,
                predicted[-1] / RADIANS_PER_COUNT,
            )
        )
    condition_rows = []
    for (duty, duration_ms), observations in sorted(grouped.items()):
        actual = np.array([item[0] for item in observations])
        predicted = np.array([item[1] for item in observations])
        condition_rows.append(
            {
                "duty": duty,
                "duration_ms": duration_ms,
                "repetitions": len(observations),
                "actual_mean_counts": float(np.mean(actual)),
                "actual_std_counts": float(np.std(actual, ddof=1)),
                "predicted_mean_counts": float(np.mean(predicted)),
                "mean_error_counts": float(np.mean(predicted - actual)),
            }
        )
    with (output_directory / "condition_summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=condition_rows[0].keys())
        writer.writeheader()
        writer.writerows(condition_rows)
    lines = [
        "# Detached-arm lumped model fit",
        "",
        "Block 5 was held out while fitting blocks 1--4. Current was not measured,",
        "so these values do not independently identify Kt, current, efficiency, or inertia.",
        "",
        "| Metric | Encoder-count RMSE |",
        "| --- | ---: |",
        f"| Current model, holdout | {metrics['baseline_holdout_rmse_counts']:.2f} |",
        f"| Fitted model, holdout | {metrics['holdout_rmse_counts']:.2f} |",
        f"| Final refit, all data | {metrics['all_data_rmse_counts']:.2f} |",
        "",
        "| Final lumped parameter | Value |",
        "| --- | ---: |",
    ]
    for name, value in dataclasses.asdict(final).items():
        lines.append(f"| `{name}` | {value:.8g} |")
    lines.extend(
        [
            "",
            "| Duty | Duration | Actual final counts | Predicted | Bias |",
            "| ---: | ---: | ---: | ---: | ---: |",
        ]
    )
    for row in condition_rows:
        lines.append(
            "| {:+.1%} | {} ms | {:.1f} +/- {:.1f} | {:.1f} | {:+.1f} |".format(
                row["duty"],
                row["duration_ms"],
                row["actual_mean_counts"],
                row["actual_std_counts"],
                row["predicted_mean_counts"],
                row["mean_error_counts"],
            )
        )
    (output_directory / "report.md").write_text("\n".join(lines) + "\n")
    return payload


def main(argv=None):
    """Fit blocks 1--4, validate on block 5, then refit the complete dataset."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native-logs", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    traces = load_traces(arguments.native_logs)
    training = tuple(trace for trace in traces if trace.block < 5)
    validation = tuple(trace for trace in traces if trace.block == 5)
    fitted = fit_parameters(training)
    final = fit_parameters(traces)
    report = write_report(arguments.output, training, validation, fitted, final)
    print(
        "FIT_OK holdout_rmse_counts={:.3f} baseline_counts={:.3f}".format(
            report["metrics"]["holdout_rmse_counts"],
            report["metrics"]["baseline_holdout_rmse_counts"],
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
