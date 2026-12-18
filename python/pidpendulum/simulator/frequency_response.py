"""Time-domain sinusoidal PWM frequency response of the simulated mechanism.

Each frequency starts independently from the stable downward equilibrium. The
input is zero-mean signed DRIVE duty, updated at the control rate and held while
the plant integrates. A least-squares lock-in fit removes output offset and
linear drift, then estimates fundamental gain and phase for arm and pendulum
truth angles. This is a nonlinear simulated describing-function measurement,
not a hardware excitation authorization or an exact global transfer function.
"""

import argparse
import concurrent.futures
import csv
import dataclasses
import json
import math
import pathlib

import numpy as np
import yaml

from pidpendulum.contracts import Action, BridgeMode

from .backend import SimBackend
from .mechanics import MechanicalParameters, ReducedFurutaPlant
from .sensors import QuantizedStateEstimator


@dataclasses.dataclass(frozen=True)
class FrequencySweepConfig:
    """Timing and excitation settings for one deterministic stepped-sine run."""

    analysis_id: str
    frequencies_hz: tuple
    duty_amplitudes: tuple
    control_period_s: float
    integration_step_s: float
    settling_duration_s: float
    measurement_cycles: int
    minimum_measurement_duration_s: float
    parallel_jobs: int = 1

    def validate(self):
        """Reject unsafe, aliased, or nondeterministic numerical settings."""
        if not self.analysis_id or not self.frequencies_hz or not self.duty_amplitudes:
            raise ValueError(
                "analysis identity, frequencies, and amplitudes are required"
            )
        if any(
            not math.isfinite(frequency) or frequency <= 0.0
            for frequency in self.frequencies_hz
        ):
            raise ValueError("frequencies must be finite and positive")
        if len(set(self.frequencies_hz)) != len(self.frequencies_hz):
            raise ValueError("frequencies must be unique")
        if len(set(self.duty_amplitudes)) != len(self.duty_amplitudes) or any(
            not math.isfinite(amplitude) or not 0.0 < amplitude <= 0.1
            for amplitude in self.duty_amplitudes
        ):
            raise ValueError("duty amplitudes must be unique and in (0, 0.1]")
        if self.control_period_s <= 0.0 or self.integration_step_s <= 0.0:
            raise ValueError("simulation intervals must be positive")
        ratio = self.control_period_s / self.integration_step_s
        if not math.isclose(ratio, round(ratio), abs_tol=1e-12):
            raise ValueError("control period must be an integer integration ratio")
        nyquist_hz = 0.5 / self.control_period_s
        if max(self.frequencies_hz) >= nyquist_hz:
            raise ValueError("excitation frequency must remain below control Nyquist")
        if self.settling_duration_s < 0.0:
            raise ValueError("settling duration must be nonnegative")
        if self.measurement_cycles < 2 or self.minimum_measurement_duration_s <= 0.0:
            raise ValueError("measurement window must contain time and cycles")
        if self.parallel_jobs < 1 or self.parallel_jobs > 16:
            raise ValueError("parallel jobs must be in [1, 16]")


@dataclasses.dataclass(frozen=True)
class FrequencyResponsePoint:
    """Fundamental response and diagnostic extrema at one excitation frequency."""

    frequency_hz: float
    duty_amplitude: float
    arm_gain_rad_per_duty: float
    arm_gain_db: float
    arm_phase_deg: float
    pendulum_gain_rad_per_duty: float
    pendulum_gain_db: float
    pendulum_phase_deg: float
    arm_sensor_gain_rad_per_duty: float
    pendulum_sensor_gain_rad_per_duty: float
    arm_encoder_amplitude_counts: float
    pendulum_adc_amplitude_counts: float
    arm_harmonic_distortion_ratio: float
    pendulum_harmonic_distortion_ratio: float
    arm_fit_residual_rms_rad: float
    pendulum_fit_residual_rms_rad: float
    peak_abs_arm_angle_rad: float
    peak_abs_pendulum_angle_rad: float
    peak_abs_motor_current_a: float


@dataclasses.dataclass(frozen=True)
class FrequencySweepResult:
    """Resolved model, excitation configuration, and ordered response points."""

    config: FrequencySweepConfig
    plant_parameters: MechanicalParameters
    motor_parameters: object
    plant_profile_id: str
    plant_profile_status: str
    plant_profile_provenance: str
    points: tuple


def _fit_fundamental(time_s, values, frequency_hz):
    """Fit offset, drift, sine, and cosine terms at one known frequency.

    For ``y = a*sin(wt) + b*cos(wt)``, amplitude is ``hypot(a,b)`` and phase
    relative to a sine input is ``atan2(b,a)``. Including a linear trend is
    important for arm angle because a free rotary coordinate can retain small
    residual drift even under a nominally zero-mean command.
    """
    absolute_time = np.asarray(time_s, dtype=np.float64)
    start_time = absolute_time[0]
    relative_time = absolute_time - start_time
    values = np.asarray(values, dtype=np.float64)
    omega_time = 2.0 * math.pi * frequency_hz * relative_time
    design = np.column_stack(
        (
            np.ones_like(relative_time),
            relative_time,
            np.sin(omega_time),
            np.cos(omega_time),
        )
    )
    coefficients, *_unused = np.linalg.lstsq(design, values, rcond=None)
    fitted = design @ coefficients
    sine_coefficient = coefficients[2]
    cosine_coefficient = coefficients[3]
    amplitude = math.hypot(sine_coefficient, cosine_coefficient)
    # The numerically well-conditioned basis begins at zero, but the commanded
    # sine has already accumulated omega*start_time phase. Subtract that input
    # phase so every reported value is output phase relative to PWM duty rather
    # than relative to the arbitrary measurement-window boundary.
    window_phase = math.atan2(cosine_coefficient, sine_coefficient)
    input_phase = 2.0 * math.pi * frequency_hz * start_time
    phase_rad = math.atan2(
        math.sin(window_phase - input_phase),
        math.cos(window_phase - input_phase),
    )
    residual_rms = float(np.sqrt(np.mean((values - fitted) ** 2)))
    return amplitude, phase_rad, residual_rms


def _gain_db(gain):
    """Convert a strictly positive angle-per-duty gain to decibels."""
    return 20.0 * math.log10(gain)


def _harmonic_distortion(time_s, values, frequency_hz, fundamental_amplitude):
    """Estimate RMS harmonics two through five relative to the fundamental."""
    if fundamental_amplitude <= 0.0:
        return 0.0
    absolute_time = np.asarray(time_s, dtype=np.float64)
    relative_time = absolute_time - absolute_time[0]
    columns = [np.ones_like(relative_time), relative_time]
    for harmonic in range(1, 6):
        phase = 2.0 * math.pi * frequency_hz * harmonic * relative_time
        columns.extend((np.sin(phase), np.cos(phase)))
    coefficients, *_unused = np.linalg.lstsq(
        np.column_stack(columns), np.asarray(values, dtype=np.float64), rcond=None
    )
    harmonic_amplitudes = [
        math.hypot(coefficients[index], coefficients[index + 1])
        for index in range(4, len(coefficients), 2)
    ]
    return math.sqrt(sum(value * value for value in harmonic_amplitudes)) / (
        fundamental_amplitude
    )


def _simulate_frequency(config, plant_parameters, frequency_hz, duty_amplitude):
    """Run one isolated frequency/amplitude case and estimate both sensors."""
    backend = SimBackend(
        plant=ReducedFurutaPlant(parameters=plant_parameters),
        integration_step_s=config.integration_step_s,
    )
    estimator = QuantizedStateEstimator(backend.sensors.parameters)
    settling_ticks = math.ceil(config.settling_duration_s / config.control_period_s)
    measurement_duration_s = max(
        config.minimum_measurement_duration_s,
        config.measurement_cycles / frequency_hz,
    )
    measurement_ticks = math.ceil(measurement_duration_s / config.control_period_s)
    total_ticks = settling_ticks + measurement_ticks
    times = []
    arm_angles = []
    pendulum_angles = []
    sensor_arm_angles = []
    sensor_pendulum_angles = []
    encoder_counts = []
    adc_counts = []
    currents = []
    for tick in range(total_ticks):
        time_s = tick * config.control_period_s
        sample = backend.acquire()
        estimated = estimator.update(sample, config.control_period_s)
        duty = duty_amplitude * math.sin(2.0 * math.pi * frequency_hz * time_s)
        backend.apply(Action(bridge_mode=BridgeMode.DRIVE, duty=duty))
        if tick >= settling_ticks:
            times.append(time_s)
            arm_angles.append(backend.plant.state.arm_position_rad)
            pendulum_angles.append(backend.plant.state.pendulum_position_rad)
            sensor_arm_angles.append(estimated.arm_position_rad)
            sensor_pendulum_angles.append(estimated.pendulum_position_rad)
            encoder_counts.append(sample.arm_encoder_count)
            adc_counts.append(sample.pendulum_adc_count)
            currents.append(backend.last_motor_result.current_a)
        backend.advance(config.control_period_s)

    arm_amplitude, arm_phase, arm_residual = _fit_fundamental(
        times, arm_angles, frequency_hz
    )
    pendulum_amplitude, pendulum_phase, pendulum_residual = _fit_fundamental(
        times, pendulum_angles, frequency_hz
    )
    sensor_arm_amplitude, _sensor_arm_phase, _sensor_arm_residual = _fit_fundamental(
        times, sensor_arm_angles, frequency_hz
    )
    sensor_pendulum_amplitude, _sensor_pendulum_phase, _sensor_pendulum_residual = (
        _fit_fundamental(times, sensor_pendulum_angles, frequency_hz)
    )
    encoder_amplitude, _encoder_phase, _encoder_residual = _fit_fundamental(
        times, encoder_counts, frequency_hz
    )
    adc_amplitude, _adc_phase, _adc_residual = _fit_fundamental(
        times, adc_counts, frequency_hz
    )
    arm_gain = arm_amplitude / duty_amplitude
    pendulum_gain = pendulum_amplitude / duty_amplitude
    return FrequencyResponsePoint(
        frequency_hz=frequency_hz,
        duty_amplitude=duty_amplitude,
        arm_gain_rad_per_duty=arm_gain,
        arm_gain_db=_gain_db(arm_gain),
        arm_phase_deg=math.degrees(arm_phase),
        pendulum_gain_rad_per_duty=pendulum_gain,
        pendulum_gain_db=_gain_db(pendulum_gain),
        pendulum_phase_deg=math.degrees(pendulum_phase),
        arm_sensor_gain_rad_per_duty=sensor_arm_amplitude / duty_amplitude,
        pendulum_sensor_gain_rad_per_duty=(sensor_pendulum_amplitude / duty_amplitude),
        arm_encoder_amplitude_counts=encoder_amplitude,
        pendulum_adc_amplitude_counts=adc_amplitude,
        arm_harmonic_distortion_ratio=_harmonic_distortion(
            times, arm_angles, frequency_hz, arm_amplitude
        ),
        pendulum_harmonic_distortion_ratio=_harmonic_distortion(
            times, pendulum_angles, frequency_hz, pendulum_amplitude
        ),
        arm_fit_residual_rms_rad=arm_residual,
        pendulum_fit_residual_rms_rad=pendulum_residual,
        peak_abs_arm_angle_rad=max(abs(value) for value in arm_angles),
        peak_abs_pendulum_angle_rad=max(abs(value) for value in pendulum_angles),
        peak_abs_motor_current_a=max(abs(value) for value in currents),
    )


def run_frequency_sweep(config, plant_parameters=None):
    """Run every amplitude/frequency case from downward rest in stable order."""
    config.validate()
    selected_plant = plant_parameters or MechanicalParameters()
    selected_plant.validate()
    cases = tuple(
        (frequency, amplitude)
        for amplitude in sorted(config.duty_amplitudes)
        for frequency in sorted(config.frequencies_hz)
    )
    if config.parallel_jobs == 1:
        points = tuple(
            _simulate_frequency(config, selected_plant, frequency, amplitude)
            for frequency, amplitude in cases
        )
    else:
        # Each worker constructs an independent backend. Reading futures in
        # submission order makes file ordering deterministic across hosts even
        # though completion order varies with scheduler load.
        with concurrent.futures.ProcessPoolExecutor(
            max_workers=config.parallel_jobs
        ) as executor:
            futures = tuple(
                executor.submit(
                    _simulate_frequency,
                    config,
                    selected_plant,
                    frequency,
                    amplitude,
                )
                for frequency, amplitude in cases
            )
            points = tuple(future.result() for future in futures)
    # Motor parameters are identical for every independently constructed point.
    motor_parameters = SimBackend().motor.parameters
    return points, motor_parameters


def _load_profile(config_path):
    """Resolve one schema-tested analysis file and its named plant profile."""
    with config_path.open() as stream:
        analysis = yaml.safe_load(stream)
    config_root = config_path.parent.parent
    plant_path = config_root / "plant" / f"{analysis['plant_profile']}.yaml"
    with plant_path.open() as stream:
        plant_profile = yaml.safe_load(stream)
    config = FrequencySweepConfig(
        analysis_id=analysis["analysis_id"],
        frequencies_hz=tuple(float(value) for value in analysis["frequencies_hz"]),
        duty_amplitudes=tuple(float(value) for value in analysis["duty_amplitudes"]),
        control_period_s=float(analysis["control_period_s"]),
        integration_step_s=float(analysis["integration_step_s"]),
        settling_duration_s=float(analysis["settling_duration_s"]),
        measurement_cycles=int(analysis["measurement_cycles"]),
        minimum_measurement_duration_s=float(
            analysis["minimum_measurement_duration_s"]
        ),
        parallel_jobs=int(analysis["parallel_jobs"]),
    )
    parameters = MechanicalParameters(**plant_profile["parameters"])
    return config, parameters, plant_profile


def _write_plot(path, points):
    """Write truth-angle gain and phase curves grouped by duty amplitude."""
    import matplotlib.pyplot as plt

    figure, axes = plt.subplots(2, 2, sharex=True, figsize=(12, 8))
    for amplitude in sorted({point.duty_amplitude for point in points}):
        selected = [point for point in points if point.duty_amplitude == amplitude]
        frequencies = np.array([point.frequency_hz for point in selected])
        label = f"{100.0 * amplitude:g}% duty"
        axes[0, 0].semilogx(
            frequencies,
            [point.arm_gain_db for point in selected],
            marker=".",
            label=label,
        )
        axes[0, 1].semilogx(
            frequencies,
            [point.pendulum_gain_db for point in selected],
            marker=".",
            label=label,
        )
        axes[1, 0].semilogx(
            frequencies,
            np.degrees(
                np.unwrap(np.radians([point.arm_phase_deg for point in selected]))
            ),
            marker=".",
        )
        axes[1, 1].semilogx(
            frequencies,
            np.degrees(
                np.unwrap(np.radians([point.pendulum_phase_deg for point in selected]))
            ),
            marker=".",
        )
    axes[0, 0].set_title("arm angle")
    axes[0, 1].set_title("pendulum angle")
    axes[0, 0].set_ylabel("gain (dB re 1 rad/duty)")
    axes[1, 0].set_ylabel("phase relative to duty (deg)")
    axes[1, 0].set_xlabel("frequency (Hz)")
    axes[1, 1].set_xlabel("frequency (Hz)")
    for axis in axes.flat:
        axis.grid(True, which="both")
    axes[0, 0].legend()
    axes[0, 1].legend()
    figure.suptitle("Simulated downward-equilibrium sinusoidal PWM response")
    figure.tight_layout()
    figure.savefig(path, dpi=160)
    plt.close(figure)


def _write_observability_plot(path, points):
    """Plot quantized sensor amplitudes and truth harmonic distortion."""
    import matplotlib.pyplot as plt

    def visible_count_amplitudes(values):
        """Hide numerical zero on log axes while preserving the raw results.

        A constant quantized sensor trace can produce a least-squares amplitude
        near machine precision rather than exactly zero.  Plotting that value
        suggests nonexistent resolution, so only the visualization masks it.
        The CSV and JSON retain the unmodified fitted value.
        """
        return [value if value >= 1.0e-6 else np.nan for value in values]

    figure, axes = plt.subplots(2, 2, sharex=True, figsize=(12, 8))
    for amplitude in sorted({point.duty_amplitude for point in points}):
        selected = [point for point in points if point.duty_amplitude == amplitude]
        frequencies = [point.frequency_hz for point in selected]
        label = f"{100.0 * amplitude:g}% duty"
        axes[0, 0].loglog(
            frequencies,
            visible_count_amplitudes(
                [point.arm_encoder_amplitude_counts for point in selected]
            ),
            marker=".",
            label=label,
        )
        axes[0, 1].loglog(
            frequencies,
            visible_count_amplitudes(
                [point.pendulum_adc_amplitude_counts for point in selected]
            ),
            marker=".",
            label=label,
        )
        axes[1, 0].loglog(
            frequencies,
            [point.arm_harmonic_distortion_ratio for point in selected],
            marker=".",
        )
        axes[1, 1].loglog(
            frequencies,
            [point.pendulum_harmonic_distortion_ratio for point in selected],
            marker=".",
        )
    axes[0, 0].set_title("arm encoder fundamental")
    axes[0, 1].set_title("pendulum ADC fundamental")
    axes[0, 0].set_ylabel("amplitude (counts)")
    # One count is a useful visual threshold for judging whether an ideal,
    # noiseless simulated response is likely to survive sensor quantization.
    axes[0, 0].axhline(1.0, color="black", linestyle="--", linewidth=0.8)
    axes[0, 1].axhline(1.0, color="black", linestyle="--", linewidth=0.8)
    axes[1, 0].set_ylabel("harmonics 2–5 / fundamental")
    axes[1, 0].set_xlabel("frequency (Hz)")
    axes[1, 1].set_xlabel("frequency (Hz)")
    for axis in axes.flat:
        axis.grid(True, which="both")
    axes[0, 0].legend()
    axes[0, 1].legend()
    figure.suptitle("Simulated sensor observability and nonlinear distortion")
    figure.tight_layout()
    figure.savefig(path, dpi=160)
    plt.close(figure)


def write_frequency_sweep(output_directory, result):
    """Write machine-readable results and a review plot without overwriting."""
    output_directory.mkdir(parents=True, exist_ok=False)
    point_dicts = [dataclasses.asdict(point) for point in result.points]
    payload = {
        "result_schema_version": 2,
        "analysis": dataclasses.asdict(result.config),
        "plant_profile": {
            "profile_id": result.plant_profile_id,
            "status": result.plant_profile_status,
            "provenance": result.plant_profile_provenance,
            "parameters": dataclasses.asdict(result.plant_parameters),
        },
        "motor_parameters": dataclasses.asdict(result.motor_parameters),
        "points": point_dicts,
        "interpretation": (
            "Nonlinear time-domain describing function around downward rest; "
            "not a powered-hardware excitation authorization."
        ),
    }
    (output_directory / "frequency_response.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n"
    )
    with (output_directory / "frequency_response.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=point_dicts[0].keys())
        writer.writeheader()
        writer.writerows(point_dicts)
    _write_plot(output_directory / "frequency_response.png", result.points)
    _write_observability_plot(
        output_directory / "sensor_observability.png", result.points
    )


def main(argv=None):
    """Run a configured sweep and write its table, manifest, and plot."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    arguments = parser.parse_args(argv)
    config, plant_parameters, plant_profile = _load_profile(arguments.config)
    points, motor_parameters = run_frequency_sweep(config, plant_parameters)
    result = FrequencySweepResult(
        config=config,
        plant_parameters=plant_parameters,
        motor_parameters=motor_parameters,
        plant_profile_id=plant_profile["profile_id"],
        plant_profile_status=plant_profile["status"],
        plant_profile_provenance=plant_profile["provenance"],
        points=points,
    )
    write_frequency_sweep(arguments.output, result)
    print(
        f"OK analysis={config.analysis_id} points={len(points)} "
        f"output={arguments.output}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
