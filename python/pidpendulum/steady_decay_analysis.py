"""Analyze detached-arm steady-speed and terminal-decay characterization.

The experiment supplies primary encoder counts at 200 Hz.  This module does
not use the runtime's instantaneous velocity field: velocity is reconstructed
by linear regression over the final second of DRIVE because count regression
is robust to encoder quantization and isolates the analysis from estimator
implementation details.

COAST and BRAKE are represented by the identifiable lumped equation

``abs(omega_dot) = decay * abs(omega) + coulomb``.

No current measurement or independent inertia measurement is present, so the
reported coefficients are acceleration-domain ratios.  They must not be
interpreted as independent motor torque, friction torque, or inertia values.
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
DRIVE_BRIDGE = 3
TERMINAL_BRIDGES = {"coast": 1, "brake": 2}
FILENAME = re.compile(
    r"^(?P<index>[0-9]{3})-.*-d(?P<duty>[0-9]+)-t[0-9]+-"
    r"(?P<mode>coast|brake)-(?P<direction>positive|negative)-v1\.jsonl$"
)


@dataclasses.dataclass(frozen=True)
class TerminalTrace:
    """One terminal trajectory and its encoder-derived initial speed.

    ``time_s`` begins at the first native-owned terminal sample.  Position is
    expressed as positive travel in the initial direction, allowing positive
    and negative rotations to share the same decay equation while retaining
    direction as an explicit grouping variable.
    """

    initial_speed_rad_s: float
    time_s: np.ndarray
    travel_rad: np.ndarray


@dataclasses.dataclass(frozen=True)
class TrialSummary:
    """Validated scalar evidence extracted from one native one-shot log."""

    index: int
    block: int
    duty: float
    terminal_mode: str
    direction: int
    mean_battery_v: float
    steady_speed_rad_s: float
    prior_speed_rad_s: float
    stopping_travel_rad: float
    time_to_95_percent_s: float
    residual_speed_rad_s: float
    trace: TerminalTrace


@dataclasses.dataclass(frozen=True)
class TerminalParameters:
    """Lumped linear and Coulomb deceleration for one mode and direction."""

    decay_per_s: float
    coulomb_rad_s2: float
    trajectory_rmse_rad: float


def _regression_speed(records):
    """Estimate angular velocity from timestamped raw encoder counts."""
    times = np.array([int(record["sample_time_ns"]) for record in records])
    times = (times - times[0]) / 1.0e9
    positions = np.array([int(record["arm_count"]) for record in records])
    positions = positions * RADIANS_PER_COUNT
    return float(np.polyfit(times, positions, 1)[0])


def terminal_travel(initial_speed_rad_s, time_s, decay_per_s, coulomb_rad_s2):
    """Return travel under linear-plus-Coulomb loss, clamped after stopping.

    Inputs are unsigned.  Coulomb loss prevents the analytical trajectory from
    accelerating through zero; all times after the calculated stop therefore
    retain the final position.
    """
    speed = float(initial_speed_rad_s)
    decay = float(decay_per_s)
    coulomb = float(coulomb_rad_s2)
    times = np.asarray(time_s, dtype=float)
    if speed <= 0.0 or decay <= 0.0 or coulomb <= 0.0:
        raise ValueError("speed, decay, and Coulomb loss must be positive")
    stop_time = math.log1p(decay * speed / coulomb) / decay
    active_time = np.minimum(times, stop_time)
    exponential = 1.0 - np.exp(-decay * active_time)
    return (
        speed / decay * exponential
        - coulomb / decay * active_time
        + coulomb / decay**2 * exponential
    )


def _time_to_fraction(time_s, travel_rad, fraction=0.95):
    """Find the first sample reaching a fraction of the robust final travel."""
    final = float(np.median(travel_rad[-200:]))
    reached = np.flatnonzero(travel_rad >= fraction * final)
    return float(time_s[reached[0]]) if len(reached) else math.nan


def load_trials(native_log_directory):
    """Validate all 72 native logs and extract regression-based measurements.

    Any fault, abort, dropped record, incomplete phase, or unexpected sample
    count rejects the dataset instead of silently producing a partial fit.
    """
    trials = []
    for path in sorted(Path(native_log_directory).glob("*.jsonl")):
        match = FILENAME.match(path.name)
        if not match:
            continue
        telemetry = []
        summary = None
        with path.open() as stream:
            for line in stream:
                record = json.loads(line)
                if record.get("type") == "telemetry":
                    telemetry.append(record)
                elif record.get("type") == "summary":
                    summary = record
        if summary is None or int(summary["dropped_records"]) != 0:
            raise ValueError(f"{path}: incomplete log or dropped records")
        if any(int(record["faults"]) != 0 for record in telemetry):
            raise ValueError(f"{path}: runtime fault in telemetry")
        if any(int(record["recipe_aborted"]) != 0 for record in telemetry):
            raise ValueError(f"{path}: recipe aborted")
        mode = match.group("mode")
        drive = [
            record
            for record in telemetry
            if int(record["applied_bridge"]) == DRIVE_BRIDGE
        ]
        terminal = [
            record
            for record in telemetry
            if int(record["applied_bridge"]) == TERMINAL_BRIDGES[mode]
        ]
        if len(drive) != 1000 or len(terminal) != 2000:
            raise ValueError(
                f"{path}: expected 1000 DRIVE and 2000 terminal samples, "
                f"found {len(drive)} and {len(terminal)}"
            )
        if not any(int(record["recipe_complete"]) != 0 for record in telemetry):
            raise ValueError(f"{path}: recipe never completed")

        steady_speed = _regression_speed(drive[-200:])
        direction = 1 if match.group("direction") == "positive" else -1
        if steady_speed * direction < -0.01:
            raise ValueError(f"{path}: encoder speed opposes commanded direction")
        terminal_times = np.array(
            [int(record["sample_time_ns"]) for record in terminal], dtype=np.int64
        )
        terminal_times = (terminal_times - terminal_times[0]) / 1.0e9
        terminal_counts = np.array(
            [int(record["arm_count"]) for record in terminal], dtype=float
        )
        signed_travel = (
            direction * (terminal_counts - terminal_counts[0]) * RADIANS_PER_COUNT
        )
        # Downsample the fit trajectory to 20 Hz.  The mechanical decay is far
        # slower than this, and equal-sized traces keep every trial equally
        # weighted without fitting redundant quantized encoder samples.
        fit_slice = slice(None, None, 10)
        trace = TerminalTrace(
            initial_speed_rad_s=abs(steady_speed),
            time_s=terminal_times[fit_slice],
            travel_rad=signed_travel[fit_slice],
        )
        trials.append(
            TrialSummary(
                index=int(match.group("index")),
                block=(int(match.group("index")) - 1) // 24 + 1,
                duty=direction * int(match.group("duty")) / 1000.0,
                terminal_mode=mode,
                direction=direction,
                mean_battery_v=float(
                    np.mean([float(record["battery_v"]) for record in drive[-200:]])
                ),
                steady_speed_rad_s=steady_speed,
                prior_speed_rad_s=_regression_speed(drive[-400:-200]),
                stopping_travel_rad=float(np.median(signed_travel[-200:])),
                time_to_95_percent_s=_time_to_fraction(terminal_times, signed_travel),
                residual_speed_rad_s=_regression_speed(terminal[-200:]),
                trace=trace,
            )
        )
    if len(trials) != 72:
        raise ValueError(f"expected 72 complete trials, found {len(trials)}")
    return tuple(trials)


def fit_terminal_parameters(trials, mode, direction):
    """Robustly fit shared terminal losses for one bridge mode and direction."""
    traces = [
        trial.trace
        for trial in trials
        if trial.terminal_mode == mode
        and trial.direction == direction
        and trial.trace.initial_speed_rad_s > 0.1
    ]
    if not traces:
        raise ValueError("terminal fit requires at least one moving trajectory")

    def _residual(values):
        decay, coulomb = values
        return np.concatenate(
            [
                (
                    terminal_travel(
                        trace.initial_speed_rad_s, trace.time_s, decay, coulomb
                    )
                    - trace.travel_rad
                )
                / math.sqrt(len(trace.time_s))
                for trace in traces
            ]
        )

    result = least_squares(
        _residual,
        np.array([0.5 if mode == "coast" else 4.0, 7.0]),
        bounds=(np.array([1.0e-6, 1.0e-6]), np.array([100.0, 100.0])),
        loss="soft_l1",
        f_scale=0.01,
    )
    if not result.success:
        raise RuntimeError(f"{mode} direction {direction} fit failed: {result.message}")
    errors = np.concatenate(
        [
            terminal_travel(trace.initial_speed_rad_s, trace.time_s, *result.x)
            - trace.travel_rad
            for trace in traces
        ]
    )
    return TerminalParameters(
        decay_per_s=float(result.x[0]),
        coulomb_rad_s2=float(result.x[1]),
        trajectory_rmse_rad=float(np.sqrt(np.mean(errors**2))),
    )


def terminal_trajectory_rmse(trials, mode, direction, parameters):
    """Evaluate fixed terminal parameters against moving trial trajectories."""
    errors = []
    for trial in trials:
        if (
            trial.terminal_mode != mode
            or trial.direction != direction
            or trial.trace.initial_speed_rad_s <= 0.1
        ):
            continue
        trace = trial.trace
        errors.append(
            terminal_travel(
                trace.initial_speed_rad_s,
                trace.time_s,
                parameters.decay_per_s,
                parameters.coulomb_rad_s2,
            )
            - trace.travel_rad
        )
    if not errors:
        raise ValueError("terminal validation requires a moving trajectory")
    combined = np.concatenate(errors)
    return float(np.sqrt(np.mean(combined**2)))


def _steady_regression(trials, direction):
    """Fit steady speed against applied bus-voltage duty for one direction."""
    selected = [
        trial
        for trial in trials
        if trial.direction == direction and abs(trial.steady_speed_rad_s) > 0.1
    ]
    voltage_duty = np.array([trial.duty * trial.mean_battery_v for trial in selected])
    speeds = np.array([trial.steady_speed_rad_s for trial in selected])
    slope, intercept = np.polyfit(voltage_duty, speeds, 1)
    predicted = slope * voltage_duty + intercept
    return {
        "moving_trials": len(selected),
        "slope_rad_s_per_v_duty": float(slope),
        "intercept_rad_s": float(intercept),
        "rmse_rad_s": float(np.sqrt(np.mean((predicted - speeds) ** 2))),
        "r_squared": float(
            1.0
            - np.sum((predicted - speeds) ** 2)
            / np.sum((speeds - np.mean(speeds)) ** 2)
        ),
    }


def _steady_validation_rmse(trials, direction, regression):
    """Evaluate a fixed moving-regime line on one independent trial block."""
    selected = [
        trial
        for trial in trials
        if trial.direction == direction and abs(trial.steady_speed_rad_s) > 0.1
    ]
    if not selected:
        raise ValueError("steady-speed validation requires a moving trial")
    predicted = np.array(
        [
            regression["slope_rad_s_per_v_duty"] * trial.duty * trial.mean_battery_v
            + regression["intercept_rad_s"]
            for trial in selected
        ]
    )
    measured = np.array([trial.steady_speed_rad_s for trial in selected])
    return float(np.sqrt(np.mean((predicted - measured) ** 2)))


def _write_plots(output_directory, trials, steady, terminal):
    """Render compact steady-speed and stopping-travel evidence plots."""
    from matplotlib import pyplot as plt

    figure, axis = plt.subplots(figsize=(8, 5))
    for direction, color, label in (
        (1, "tab:blue", "positive"),
        (-1, "tab:orange", "negative"),
    ):
        selected = [trial for trial in trials if trial.direction == direction]
        x = np.array([trial.duty * trial.mean_battery_v for trial in selected])
        y = np.array([trial.steady_speed_rad_s for trial in selected])
        axis.scatter(x, y, color=color, alpha=0.75, label=f"{label} trials")
        regression = steady[label]
        line_x = np.linspace(min(x), max(x), 100)
        axis.plot(
            line_x,
            regression["slope_rad_s_per_v_duty"] * line_x
            + regression["intercept_rad_s"],
            color=color,
        )
    axis.axhline(0.0, color="black", linewidth=0.7)
    axis.axvline(0.0, color="black", linewidth=0.7)
    axis.set(xlabel="Bus voltage x duty (V)", ylabel="Steady arm speed (rad/s)")
    axis.grid(alpha=0.25)
    axis.legend()
    figure.tight_layout()
    figure.savefig(output_directory / "steady_speed.png", dpi=160)
    plt.close(figure)

    figure, axis = plt.subplots(figsize=(8, 5))
    colors = {
        ("coast", 1): "tab:blue",
        ("coast", -1): "tab:cyan",
        ("brake", 1): "tab:red",
        ("brake", -1): "tab:orange",
    }
    for (mode, direction), parameters in terminal.items():
        selected = [
            trial
            for trial in trials
            if trial.terminal_mode == mode
            and trial.direction == direction
            and abs(trial.steady_speed_rad_s) > 0.1
        ]
        speeds = np.array([abs(trial.steady_speed_rad_s) for trial in selected])
        travel = np.array([trial.stopping_travel_rad for trial in selected])
        label = f"{mode}, {'+' if direction > 0 else '-'}"
        color = colors[(mode, direction)]
        axis.scatter(speeds, travel, color=color, alpha=0.75, label=label)
        line_speed = np.linspace(max(0.01, min(speeds)), max(speeds), 120)
        far_time = np.full_like(line_speed, 100.0)
        line_travel = np.array(
            [
                terminal_travel(
                    speed,
                    far_time[offset : offset + 1],
                    parameters.decay_per_s,
                    parameters.coulomb_rad_s2,
                )[0]
                for offset, speed in enumerate(line_speed)
            ]
        )
        axis.plot(line_speed, line_travel, color=color)
    axis.set(
        xlabel="Speed at terminal transition (rad/s)", ylabel="Stopping travel (rad)"
    )
    axis.grid(alpha=0.25)
    axis.legend()
    figure.tight_layout()
    figure.savefig(output_directory / "terminal_stopping_travel.png", dpi=160)
    plt.close(figure)


def write_report(output_directory, trials):
    """Write CSV, JSON, Markdown, and plots without altering plant parameters."""
    output_directory.mkdir(parents=True, exist_ok=False)
    training = tuple(trial for trial in trials if trial.block < 3)
    holdout = tuple(trial for trial in trials if trial.block == 3)
    steady = {
        "positive": _steady_regression(trials, 1),
        "negative": _steady_regression(trials, -1),
    }
    training_steady = {
        "positive": _steady_regression(training, 1),
        "negative": _steady_regression(training, -1),
    }
    terminal = {
        (mode, direction): fit_terminal_parameters(trials, mode, direction)
        for mode in ("coast", "brake")
        for direction in (1, -1)
    }
    training_terminal = {
        (mode, direction): fit_terminal_parameters(training, mode, direction)
        for mode in ("coast", "brake")
        for direction in (1, -1)
    }
    validation = {
        "training_blocks": [1, 2],
        "holdout_block": 3,
        "steady_speed_holdout_rmse_rad_s": {
            label: _steady_validation_rmse(holdout, direction, training_steady[label])
            for label, direction in (("positive", 1), ("negative", -1))
        },
        "terminal_holdout_rmse_rad": {
            f"{mode}_{'positive' if direction > 0 else 'negative'}": terminal_trajectory_rmse(
                holdout, mode, direction, training_terminal[(mode, direction)]
            )
            for mode in ("coast", "brake")
            for direction in (1, -1)
        },
        "training_terminal_parameters": {
            f"{mode}_{'positive' if direction > 0 else 'negative'}": dataclasses.asdict(
                parameters
            )
            for (mode, direction), parameters in training_terminal.items()
        },
    }
    stalled = [trial.index for trial in trials if abs(trial.steady_speed_rad_s) <= 0.1]
    payload = {
        "schema_version": 1,
        "analysis": "detached-arm-steady-decay-v1",
        "trial_count": len(trials),
        "stalled_trial_indices": stalled,
        "steady_speed_regression": steady,
        "terminal_parameters": {
            f"{mode}_{'positive' if direction > 0 else 'negative'}": dataclasses.asdict(
                parameters
            )
            for (mode, direction), parameters in terminal.items()
        },
        "validation": validation,
    }
    (output_directory / "analysis.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n"
    )
    fieldnames = [
        field.name
        for field in dataclasses.fields(TrialSummary)
        if field.name != "trace"
    ]
    with (output_directory / "trials.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        for trial in trials:
            writer.writerow({name: getattr(trial, name) for name in fieldnames})

    lines = [
        "# Detached-arm steady-speed and terminal-decay analysis",
        "",
        f"All {len(trials)} native trials passed structural validation with zero dropped records.",
        "Velocity is reconstructed from encoder counts; runtime estimator velocity is not used.",
        "",
        "| Direction | Moving trials | Steady slope (rad/s per V-duty) | Intercept (rad/s) | RMSE (rad/s) | R2 |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for label in ("positive", "negative"):
        values = steady[label]
        lines.append(
            f"| {label} | {values['moving_trials']} | {values['slope_rad_s_per_v_duty']:.4f} | "
            f"{values['intercept_rad_s']:+.4f} | {values['rmse_rad_s']:.4f} | {values['r_squared']:.5f} |"
        )
    lines.extend(
        [
            "",
            f"Stalled trials (absolute final-second speed <= 0.1 rad/s): {stalled or 'none'}.",
            "",
            "| Terminal mode | Direction | Decay (1/s) | Coulomb loss (rad/s2) | Trajectory RMSE (rad) |",
            "| --- | --- | ---: | ---: | ---: |",
        ]
    )
    for (mode, direction), parameters in terminal.items():
        lines.append(
            f"| {mode} | {'positive' if direction > 0 else 'negative'} | "
            f"{parameters.decay_per_s:.6f} | {parameters.coulomb_rad_s2:.6f} | "
            f"{parameters.trajectory_rmse_rad:.4f} |"
        )
    lines.extend(
        [
            "",
            "Blocks 1--2 were also fitted independently and block 3 was held out.",
            "",
            "| Holdout metric | Positive | Negative |",
            "| --- | ---: | ---: |",
            (
                "| Steady-speed RMSE (rad/s) | "
                f"{validation['steady_speed_holdout_rmse_rad_s']['positive']:.4f} | "
                f"{validation['steady_speed_holdout_rmse_rad_s']['negative']:.4f} |"
            ),
            (
                "| COAST trajectory RMSE (rad) | "
                f"{validation['terminal_holdout_rmse_rad']['coast_positive']:.4f} | "
                f"{validation['terminal_holdout_rmse_rad']['coast_negative']:.4f} |"
            ),
            (
                "| BRAKE trajectory RMSE (rad) | "
                f"{validation['terminal_holdout_rmse_rad']['brake_positive']:.4f} | "
                f"{validation['terminal_holdout_rmse_rad']['brake_negative']:.4f} |"
            ),
            "",
            "The fit is a lumped acceleration-domain description. Without measured current or",
            "independently changed inertia, it does not separately identify torque constant,",
            "bridge loss, gearbox efficiency, friction torque, or arm inertia.",
        ]
    )
    (output_directory / "report.md").write_text("\n".join(lines) + "\n")
    _write_plots(output_directory, trials, steady, terminal)
    return payload


def main(argv=None):
    """Validate one completed experiment and generate its analysis artifacts."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native-logs", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    trials = load_trials(arguments.native_logs)
    result = write_report(arguments.output, trials)
    print(
        f"ANALYSIS_OK trials={result['trial_count']} "
        f"stalled={len(result['stalled_trial_indices'])}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
