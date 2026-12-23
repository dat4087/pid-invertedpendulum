"""Search hybrid swing-up settings using explicit motion-quality metrics.

Successful final balance alone is not a sufficient swing-up objective: a
controller can reach upright after repeatedly spinning the pendulum and letting
the arm drift through several turns.  This module evaluates a deterministic
grid against the characterized nonlinear plant and ranks only accepted
captures by pre-capture rotation, excursion, speed, saturation, and time.
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import itertools
import json
import math
import pathlib

import numpy as np
import yaml

from .balance_evaluation import load_upright_observer_config
from .hybrid_evaluation import load_hybrid_config, run_hybrid_evaluation


@dataclasses.dataclass(frozen=True)
class HybridTuningAxes:
    """Finite candidate axes for the swing-up portion of the hybrid control."""

    swing_energy_gain: tuple
    far_target_energy_scale: tuple
    swing_maximum_duty: tuple
    swing_maximum_duty_rate_per_s: tuple
    startup_duty: tuple
    swing_arm_position_gain: tuple
    swing_arm_velocity_gain: tuple

    def validate(self):
        """Reject empty, duplicate, nonfinite, or physically invalid axes."""
        for field in dataclasses.fields(self):
            values = getattr(self, field.name)
            if not values or len(values) != len(set(values)):
                raise ValueError(f"{field.name} requires unique candidate values")
            if any(not math.isfinite(value) or value < 0.0 for value in values):
                raise ValueError(f"{field.name} candidates must be nonnegative")
        if any(value <= 0.0 for value in self.swing_energy_gain):
            raise ValueError("energy gains must be positive")
        if any(value <= 0.0 for value in self.far_target_energy_scale):
            raise ValueError("target energy scales must be positive")
        if any(not 0.0 < value <= 1.0 for value in self.swing_maximum_duty):
            raise ValueError("maximum duties must lie in (0, 1]")
        if any(value <= 0.0 for value in self.swing_maximum_duty_rate_per_s):
            raise ValueError("duty slew rates must be positive")


@dataclasses.dataclass(frozen=True)
class HybridTuningResult:
    """Candidate settings, hybrid outcome, and pre-capture motion metrics."""

    swing_energy_gain: float
    far_target_energy_scale: float
    swing_maximum_duty: float
    swing_maximum_duty_rate_per_s: float
    startup_duty: float
    swing_arm_position_gain: float
    swing_arm_velocity_gain: float
    accepted: bool
    capture_time_s: float | None
    pendulum_span_revolutions: float
    arm_span_revolutions: float
    peak_pendulum_speed_rad_s: float
    peak_arm_speed_rad_s: float
    duty_saturation_fraction: float
    score: float


def _candidate_configs(base, axes):
    """Yield the Cartesian tuning grid in a stable, reproducible order."""
    names = tuple(field.name for field in dataclasses.fields(axes))
    values = (getattr(axes, name) for name in names)
    for candidate in itertools.product(*values):
        yield dataclasses.replace(base, **dict(zip(names, candidate, strict=True)))


def evaluate_hybrid_tuning_candidate(config, observer_config):
    """Run one candidate and score motion strictly before its first capture."""
    summary, simulation, _modes = run_hybrid_evaluation(config, observer_config)
    records = simulation.records
    capture_s = summary.first_capture_time_s
    selected = [
        record
        for record in records
        if capture_s is None or record.release_time_ns * 1e-9 < capture_s
    ]
    arm = np.asarray([record.true_state.arm_position_rad for record in selected])
    pendulum = np.asarray(
        [record.true_state.pendulum_position_rad for record in selected]
    )
    arm_speed = np.asarray(
        [record.true_state.arm_velocity_rad_s for record in selected]
    )
    pendulum_speed = np.asarray(
        [record.true_state.pendulum_velocity_rad_s for record in selected]
    )
    duty = np.asarray([record.applied_action.duty for record in selected])
    pendulum_span = float(np.ptp(pendulum) / (2.0 * math.pi))
    arm_span = float(np.ptp(arm) / (2.0 * math.pi))
    peak_pendulum_speed = float(np.max(np.abs(pendulum_speed)))
    peak_arm_speed = float(np.max(np.abs(arm_speed)))
    saturation = float(
        np.mean(
            np.isclose(np.abs(duty), config.swing_maximum_duty, rtol=0.0, atol=1e-12)
        )
    )
    # A large fixed rejection cost keeps every accepted capture ahead of every
    # failure. Remaining normalized terms express the desired motion quality;
    # they are ranking weights rather than physical acceptance boundaries.
    score = (
        (0.0 if summary.accepted else 1_000.0)
        + 20.0 * pendulum_span
        + 8.0 * arm_span
        + 0.5 * peak_pendulum_speed
        + 0.5 * peak_arm_speed
        + 20.0 * saturation
        + (capture_s if capture_s is not None else config.duration_s)
    )
    return HybridTuningResult(
        swing_energy_gain=config.swing_energy_gain,
        far_target_energy_scale=config.far_target_energy_scale,
        swing_maximum_duty=config.swing_maximum_duty,
        swing_maximum_duty_rate_per_s=config.swing_maximum_duty_rate_per_s,
        startup_duty=config.startup_duty,
        swing_arm_position_gain=config.swing_arm_position_gain,
        swing_arm_velocity_gain=config.swing_arm_velocity_gain,
        accepted=summary.accepted,
        capture_time_s=capture_s,
        pendulum_span_revolutions=pendulum_span,
        arm_span_revolutions=arm_span,
        peak_pendulum_speed_rad_s=peak_pendulum_speed,
        peak_arm_speed_rad_s=peak_arm_speed,
        duty_saturation_fraction=saturation,
        score=score,
    )


def load_hybrid_tuning_axes(path):
    """Load strict tuning axes without permitting arbitrary config overrides."""
    payload = yaml.safe_load(pathlib.Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise TypeError("hybrid tuning configuration must be a mapping")
    if payload.pop("schema_version", None) != 1:
        raise ValueError("hybrid tuning schema version one is required")
    known = {field.name for field in dataclasses.fields(HybridTuningAxes)}
    unknown = set(payload) - known
    if unknown:
        raise ValueError(f"unknown hybrid tuning axes: {sorted(unknown)}")
    axes = HybridTuningAxes(**{name: tuple(payload[name]) for name in known})
    axes.validate()
    return axes


def run_hybrid_tuning(base, observer, axes):
    """Evaluate and return the complete grid sorted by quality score."""
    axes.validate()
    results = [
        evaluate_hybrid_tuning_candidate(candidate, observer)
        for candidate in _candidate_configs(base, axes)
    ]
    return tuple(sorted(results, key=lambda result: result.score))


def write_hybrid_tuning(path, base, axes, results):
    """Write JSON and CSV reports into a newly created output directory."""
    destination = pathlib.Path(path)
    destination.mkdir(parents=True, exist_ok=False)
    payload = {
        "result_schema_version": 1,
        "base_config": dataclasses.asdict(base),
        "tuning_axes": dataclasses.asdict(axes),
        "results": [dataclasses.asdict(result) for result in results],
    }
    (destination / "hybrid_tuning.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    with (destination / "hybrid_tuning.csv").open(
        "w", newline="", encoding="utf-8"
    ) as stream:
        writer = csv.DictWriter(
            stream, fieldnames=[field.name for field in dataclasses.fields(results[0])]
        )
        writer.writeheader()
        writer.writerows(dataclasses.asdict(result) for result in results)


def main(argv=None):
    """Run a versioned deterministic tuning grid from command-line inputs."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=pathlib.Path)
    parser.add_argument("--observer-config", required=True, type=pathlib.Path)
    parser.add_argument("--tuning-config", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    arguments = parser.parse_args(argv)
    base = load_hybrid_config(arguments.config)
    observer = load_upright_observer_config(arguments.observer_config)
    axes = load_hybrid_tuning_axes(arguments.tuning_config)
    results = run_hybrid_tuning(base, observer, axes)
    write_hybrid_tuning(arguments.output, base, axes, results)
    accepted = sum(result.accepted for result in results)
    print(
        f"OK candidates={len(results)} accepted={accepted} "
        f"best_score={results[0].score:.3f} output={arguments.output}"
    )


if __name__ == "__main__":
    main()
