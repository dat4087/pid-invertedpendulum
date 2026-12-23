"""Evaluate local upright LQR capture cases through the sensor pipeline.

This module deliberately starts near upright; it neither performs swing-up nor
authorizes hardware. Every case uses quantized positions, timestamp-aware
filtered velocities, nonlinear mechanics, motor saturation, and the same
control scheduling order used by the other simulator experiments.
"""

from __future__ import annotations

import dataclasses
import math
import pathlib

import numpy as np
import yaml

from .backend import SimBackend
from .balance_design import (
    design_discrete_lqr,
    design_upright_observer,
    load_balance_plant_profile,
)
from .controllers import LqrBalanceController, ObserverLqrBalanceController
from .mechanics import PlantState, ReducedFurutaPlant
from .motor import MotorParameters, QuasiStaticMotor
from .runner import SimulationConfig, run_simulation
from .sensors import SensorModel, SensorParameters


@dataclasses.dataclass(frozen=True)
class BalanceEvaluationConfig:
    """Initial offsets, timing, estimator bandwidth, and actuator limits."""

    schema_version: int = 1
    analysis_id: str = "upright-lqr-nominal-v1"
    plant_profile_path: str = "config/plant/restrained_decay_v1.yaml"
    initial_offsets_deg: tuple = (1.0, 2.0, 5.0, 10.0, 15.0)
    duration_s: float = 5.0
    control_period_s: float = 0.005
    integration_step_s: float = 0.00025
    velocity_filter_cutoff_hz: float = 8.0
    maximum_duty: float = 0.4
    maximum_duty_rate_per_s: float = 20.0
    settling_error_rad: float = math.radians(1.0)
    settling_rate_rad_s: float = 0.5
    maximum_peak_current_a: float = 1.0
    maximum_steady_state_rms_current_a: float = 0.075
    maximum_steady_state_rms_duty_delta: float = 0.03
    maximum_steady_state_duty_reversals_per_s: float = 40.0
    maximum_steady_state_duty_saturation_fraction: float = 0.01

    def validate(self):
        """Reject empty, duplicate, nonlocal, or physically invalid settings."""
        if (
            self.schema_version != 1
            or not self.analysis_id
            or not self.plant_profile_path
        ):
            raise ValueError("supported schema version and analysis identity required")
        if not self.initial_offsets_deg or len(set(self.initial_offsets_deg)) != len(
            self.initial_offsets_deg
        ):
            raise ValueError("unique initial offsets are required")
        if any(
            not math.isfinite(value) or not 0.0 < value < 25.0
            for value in self.initial_offsets_deg
        ):
            raise ValueError("initial offsets must be finite and in (0, 25) degrees")
        positive = (
            self.duration_s,
            self.control_period_s,
            self.integration_step_s,
            self.velocity_filter_cutoff_hz,
            self.maximum_duty,
            self.maximum_duty_rate_per_s,
            self.settling_error_rad,
            self.settling_rate_rad_s,
            self.maximum_peak_current_a,
            self.maximum_steady_state_rms_current_a,
            self.maximum_steady_state_rms_duty_delta,
            self.maximum_steady_state_duty_reversals_per_s,
            self.maximum_steady_state_duty_saturation_fraction,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in positive):
            raise ValueError("balance timing and limits must be finite and positive")
        if self.maximum_duty > 1.0:
            raise ValueError("maximum duty cannot exceed one")
        for interval in (self.duration_s, self.control_period_s):
            ratio = interval / self.integration_step_s
            if not math.isclose(ratio, round(ratio), abs_tol=1e-12):
                raise ValueError("run intervals must be integration-step multiples")


@dataclasses.dataclass(frozen=True)
class BalanceSummary:
    """Closed-loop outcome and safety-relevant extrema for one initial offset."""

    initial_offset_deg: float
    aborted: bool
    settled: bool
    settling_time_s: float | None
    final_upright_error_rad: float
    rms_upright_error_rad: float
    peak_upright_error_rad: float
    peak_abs_duty: float
    peak_abs_modeled_current_a: float
    peak_abs_arm_velocity_rad_s: float
    peak_abs_arm_excursion_rad: float
    steady_state_rms_current_a: float
    steady_state_rms_duty_delta: float
    steady_state_duty_reversals_per_s: float
    steady_state_duty_saturation_fraction: float


@dataclasses.dataclass(frozen=True)
class BalanceRobustnessCase:
    """One independent or deliberately combined model/sensor perturbation.

    Multipliers apply to the nominal parameters used to design the fixed LQR;
    the controller is not redesigned per case. Initial rates represent a
    reproducible impulse-like capture disturbance. ``observation_delay_ticks``
    delays complete estimated states by integer 5 ms releases and therefore
    includes both positions and filtered velocities.
    """

    case_id: str
    arm_inertia_scale: float = 1.0
    pendulum_inertia_scale: float = 1.0
    pendulum_mass_scale: float = 1.0
    arm_friction_scale: float = 1.0
    pendulum_friction_scale: float = 1.0
    motor_torque_scale: float = 1.0
    motor_resistance_scale: float = 1.0
    bus_voltage_v: float = 7.4
    sensor_noise_peak_counts: int = 0
    dropout_period_samples: int = 0
    dropout_duration_samples: int = 0
    dropout_start_sample: int = 101
    initial_arm_rate_rad_s: float = 0.0
    initial_pendulum_rate_rad_s: float = 0.0
    observation_delay_ticks: int = 0

    def validate(self):
        """Reject unnamed, nonphysical, or internally inconsistent cases."""
        if not self.case_id:
            raise ValueError("robustness case identity is required")
        scales = (
            self.arm_inertia_scale,
            self.pendulum_inertia_scale,
            self.pendulum_mass_scale,
            self.arm_friction_scale,
            self.pendulum_friction_scale,
            self.motor_torque_scale,
            self.motor_resistance_scale,
            self.bus_voltage_v,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in scales):
            raise ValueError("robustness scales and bus voltage must be positive")
        if self.sensor_noise_peak_counts < 0:
            raise ValueError("sensor noise must be nonnegative")
        if self.dropout_period_samples < 0 or self.dropout_duration_samples < 0:
            raise ValueError("dropout schedule must be nonnegative")
        if self.dropout_period_samples == 0 and self.dropout_duration_samples:
            raise ValueError("dropout duration requires a nonzero period")
        if self.dropout_period_samples and (
            self.dropout_duration_samples >= self.dropout_period_samples
        ):
            raise ValueError("dropout duration must be shorter than its period")
        if self.dropout_start_sample < 1:
            raise ValueError("dropout start sample must be positive")
        if self.observation_delay_ticks < 0:
            raise ValueError("observation delay must be nonnegative")
        rates = (self.initial_arm_rate_rad_s, self.initial_pendulum_rate_rad_s)
        if any(not math.isfinite(value) for value in rates):
            raise ValueError("initial disturbance rates must be finite")


@dataclasses.dataclass(frozen=True)
class BalanceRobustnessSummary:
    """Case identity plus the ordinary balance metrics for one signed offset."""

    case_id: str
    offset_deg: float
    balance: BalanceSummary


@dataclasses.dataclass(frozen=True)
class BalanceRobustnessConfig:
    """Versioned signed offsets and perturbation cases for one sweep."""

    schema_version: int
    analysis_id: str
    signed_offsets_deg: tuple
    cases: tuple

    def validate(self):
        """Require the supported schema and unique, valid cases and offsets."""
        if self.schema_version != 1 or not self.analysis_id:
            raise ValueError("supported robustness schema and identity required")
        if not self.signed_offsets_deg or len(set(self.signed_offsets_deg)) != len(
            self.signed_offsets_deg
        ):
            raise ValueError("unique signed robustness offsets are required")
        if any(
            not math.isfinite(value) or value == 0.0 or abs(value) >= 25.0
            for value in self.signed_offsets_deg
        ):
            raise ValueError("nonzero offsets must lie strictly inside 25 degrees")
        case_ids = [case.case_id for case in self.cases]
        if not self.cases or len(case_ids) != len(set(case_ids)):
            raise ValueError("unique robustness cases are required")
        for case in self.cases:
            case.validate()


@dataclasses.dataclass(frozen=True)
class UprightObserverConfig:
    """Versioned covariance tuning assumptions for the upright observer."""

    schema_version: int
    design_id: str
    process_covariance_diagonal: tuple
    measurement_covariance_diagonal: tuple

    def validate(self):
        """Require supported identity and positive canonical covariance shapes."""
        if self.schema_version != 1 or not self.design_id:
            raise ValueError("supported observer schema and identity required")
        if (
            len(self.process_covariance_diagonal) != 4
            or len(self.measurement_covariance_diagonal) != 2
        ):
            raise ValueError("observer covariance diagonals require four/two values")
        values = (
            *self.process_covariance_diagonal,
            *self.measurement_covariance_diagonal,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in values):
            raise ValueError("observer covariances must be finite and positive")


class _DelayedStateController:
    """Delay controller observations by a fixed number of complete releases."""

    def __init__(self, controller, delay_ticks):
        self.controller = controller
        self.delay_ticks = delay_ticks
        self.controller_id = f"{controller.controller_id}-delay-{delay_ticks}"
        self._queue = []

    @property
    def aborted(self):
        """Expose the wrapped controller's latched terminal state."""
        return self.controller.aborted

    def reset(self):
        """Clear both delayed observations and wrapped controller state."""
        self._queue.clear()
        self.controller.reset()

    def step(self, state, dt_s):
        """Return STANDBY during fill, then control the delayed observation."""
        from pidpendulum.contracts import Action

        self._queue.append(state)
        if len(self._queue) <= self.delay_ticks:
            return Action()
        return self.controller.step(self._queue.pop(0), dt_s)


def _upright_error(angle_rad):
    """Return the shortest signed pendulum displacement from upright."""
    return math.atan2(math.sin(angle_rad - math.pi), math.cos(angle_rad - math.pi))


def _settling_time(records, config):
    """Return the first instant after which error and rate stay in tolerance."""
    inside = [
        abs(_upright_error(record.true_state.pendulum_position_rad))
        <= config.settling_error_rad
        and abs(record.true_state.pendulum_velocity_rad_s) <= config.settling_rate_rad_s
        for record in records
    ]
    suffix_all = True
    earliest = None
    for record, is_inside in reversed(list(zip(records, inside, strict=True))):
        suffix_all = suffix_all and is_inside
        if suffix_all:
            earliest = record.release_time_ns * 1e-9
    return earliest


def _steady_state_actuator_metrics(records, config, window_s=2.0, deadband=0.02):
    """Measure final-window current and command chatter independently of capture.

    The last two seconds exclude most initial recovery authority while retaining
    400 samples at 200 Hz. A reversal requires consecutive commands on opposite
    sides of a 2% duty deadband, so crossings caused only by exact numeric zero
    do not inflate the count. Saturation uses the configured duty limit.
    """
    sample_count = min(len(records), round(window_s / config.control_period_s))
    selected = records[-sample_count:]
    duties = np.array([record.applied_action.duty for record in selected])
    currents = np.array([record.motor_current_a for record in selected])
    differences = np.diff(duties)
    active_signs = np.sign(duties[np.abs(duties) >= deadband])
    reversals = int(np.count_nonzero(np.diff(active_signs) != 0))
    represented_duration_s = max(
        config.control_period_s, (len(selected) - 1) * config.control_period_s
    )
    return (
        float(np.sqrt(np.mean(np.square(currents)))),
        float(np.sqrt(np.mean(np.square(differences)))) if len(differences) else 0.0,
        reversals / represented_duration_s,
        float(
            np.mean(
                np.isclose(
                    np.abs(duties),
                    config.maximum_duty,
                    rtol=0.0,
                    atol=1e-12,
                )
            )
        ),
    )


def meets_balance_acceptance(summary, config):
    """Apply versioned settling, current, and actuator-activity requirements."""
    return (
        not summary.aborted
        and summary.settled
        and summary.peak_abs_modeled_current_a < config.maximum_peak_current_a
        and summary.steady_state_rms_current_a
        <= config.maximum_steady_state_rms_current_a
        and summary.steady_state_rms_duty_delta
        <= config.maximum_steady_state_rms_duty_delta
        and summary.steady_state_duty_reversals_per_s
        <= config.maximum_steady_state_duty_reversals_per_s
        and summary.steady_state_duty_saturation_fraction
        <= config.maximum_steady_state_duty_saturation_fraction
    )


def simulate_balance_case(
    selected,
    offset_deg,
    case,
    use_observer=False,
    observer_config=None,
    controller_implementation="python",
):
    """Return summary and full records for one signed robustness case.

    The public record return supports plots and animations without rerunning a
    subtly different simulation path. Callers must treat plant truth in these
    records as analysis output; it is never controller input.
    """
    selected.validate()
    case.validate()
    if controller_implementation not in ("python", "native"):
        raise ValueError("controller implementation must be 'python' or 'native'")
    if controller_implementation == "native" and not use_observer:
        raise ValueError("native balance currently requires the position observer")
    # Design and nonlinear truth share characterized geometry/inertia. The
    # design helper removes Coulomb friction only while taking its Jacobian;
    # the nonlinear plant below retains the measured sliding-friction torque.
    nominal_plant, plant_profile_id = load_balance_plant_profile(
        selected.plant_profile_path
    )
    plant_parameters = dataclasses.replace(
        nominal_plant,
        arm_inertia_kg_m2=(nominal_plant.arm_inertia_kg_m2 * case.arm_inertia_scale),
        pendulum_pivot_inertia_kg_m2=(
            nominal_plant.pendulum_pivot_inertia_kg_m2 * case.pendulum_inertia_scale
        ),
        pendulum_mass_kg=(nominal_plant.pendulum_mass_kg * case.pendulum_mass_scale),
        arm_viscous_friction_n_m_s=(
            nominal_plant.arm_viscous_friction_n_m_s * case.arm_friction_scale
        ),
        pendulum_viscous_friction_n_m_s=(
            nominal_plant.pendulum_viscous_friction_n_m_s * case.pendulum_friction_scale
        ),
        pendulum_coulomb_friction_n_m=(
            nominal_plant.pendulum_coulomb_friction_n_m * case.pendulum_friction_scale
        ),
    )
    nominal_motor = MotorParameters()
    motor_parameters = dataclasses.replace(
        nominal_motor,
        torque_constant_n_m_a=(
            nominal_motor.torque_constant_n_m_a * case.motor_torque_scale
        ),
        resistance_ohm=nominal_motor.resistance_ohm * case.motor_resistance_scale,
        bus_voltage_v=case.bus_voltage_v,
    )
    plant = ReducedFurutaPlant(
        parameters=plant_parameters,
        initial_state=PlantState(
            pendulum_position_rad=math.pi + math.radians(offset_deg),
            arm_velocity_rad_s=case.initial_arm_rate_rad_s,
            pendulum_velocity_rad_s=case.initial_pendulum_rate_rad_s,
        ),
    )
    sensors = SensorModel(
        SensorParameters(
            velocity_filter_cutoff_hz=selected.velocity_filter_cutoff_hz,
            slip_ring_noise_peak_counts=case.sensor_noise_peak_counts,
            slip_ring_dropout_period_samples=case.dropout_period_samples,
            slip_ring_dropout_duration_samples=case.dropout_duration_samples,
            slip_ring_dropout_start_sample=case.dropout_start_sample,
        )
    )
    design = design_discrete_lqr(
        plant_parameters=nominal_plant,
        sample_period_s=selected.control_period_s,
        plant_profile_id=plant_profile_id,
    )
    controller_settings = {
        "gain_voltage": design.gain_voltage,
        "bus_voltage_v": case.bus_voltage_v,
        "maximum_duty": selected.maximum_duty,
        "maximum_duty_rate_per_s": selected.maximum_duty_rate_per_s,
    }
    if use_observer:
        if observer_config is None:
            observer = design_upright_observer(design)
        else:
            observer_config.validate()
            observer = design_upright_observer(
                design,
                observer_config.process_covariance_diagonal,
                observer_config.measurement_covariance_diagonal,
            )
        observer_settings = {
            "discrete_a": design.discrete_a,
            "discrete_b_voltage": design.discrete_b_voltage,
            "correction_gain": observer.correction_gain,
            "sample_period_s": selected.control_period_s,
            **controller_settings,
        }
        if controller_implementation == "native":
            # Import only when selected so pure-Python simulation does not
            # require a configured host build or pybind11 extension.
            from pidpendulum.native_controller import (
                NativeObserverLqrBalanceController,
            )

            base_controller = NativeObserverLqrBalanceController(**observer_settings)
        else:
            base_controller = ObserverLqrBalanceController(**observer_settings)
    else:
        base_controller = LqrBalanceController(**controller_settings)
    controller = _DelayedStateController(base_controller, case.observation_delay_ticks)
    result = run_simulation(
        SimBackend(
            plant=plant,
            motor=QuasiStaticMotor(motor_parameters),
            sensors=sensors,
            integration_step_s=selected.integration_step_s,
        ),
        controller=controller,
        config=SimulationConfig(
            duration_s=selected.duration_s,
            control_period_s=selected.control_period_s,
            visualization_period_s=selected.control_period_s,
        ),
    )
    records = result.records
    errors = np.array(
        [_upright_error(record.true_state.pendulum_position_rad) for record in records]
    )
    arm_origin = records[0].true_state.arm_position_rad
    settling_time = _settling_time(records, selected)
    actuator_metrics = _steady_state_actuator_metrics(records, selected)
    summary = BalanceSummary(
        initial_offset_deg=offset_deg,
        aborted=controller.aborted,
        settled=settling_time is not None,
        settling_time_s=settling_time,
        final_upright_error_rad=float(abs(errors[-1])),
        rms_upright_error_rad=float(np.sqrt(np.mean(np.square(errors)))),
        peak_upright_error_rad=float(np.max(np.abs(errors))),
        peak_abs_duty=max(abs(record.applied_action.duty) for record in records),
        peak_abs_modeled_current_a=max(
            abs(record.motor_current_a) for record in records
        ),
        peak_abs_arm_velocity_rad_s=max(
            abs(record.true_state.arm_velocity_rad_s) for record in records
        ),
        peak_abs_arm_excursion_rad=max(
            abs(record.true_state.arm_position_rad - arm_origin) for record in records
        ),
        steady_state_rms_current_a=actuator_metrics[0],
        steady_state_rms_duty_delta=actuator_metrics[1],
        steady_state_duty_reversals_per_s=actuator_metrics[2],
        steady_state_duty_saturation_fraction=actuator_metrics[3],
    )
    return summary, result


def run_balance_evaluation(config=None):
    """Run deterministic positive-offset nominal cases in stable order."""
    selected = config or BalanceEvaluationConfig()
    selected.validate()
    nominal = BalanceRobustnessCase(case_id="nominal")
    return tuple(
        simulate_balance_case(selected, offset_deg, nominal)[0]
        for offset_deg in selected.initial_offsets_deg
    )


def run_balance_robustness_evaluation(
    config,
    cases,
    signed_offsets_deg,
    use_observer=False,
    observer_config=None,
    controller_implementation="python",
):
    """Run a fixed nominal LQR architecture across cases and signed offsets."""
    config.validate()
    case_ids = [case.case_id for case in cases]
    if not cases or len(case_ids) != len(set(case_ids)):
        raise ValueError("unique robustness cases are required")
    if not signed_offsets_deg or any(
        not math.isfinite(value) or abs(value) >= 25.0 for value in signed_offsets_deg
    ):
        raise ValueError("finite signed offsets inside 25 degrees are required")
    for case in cases:
        case.validate()
    return tuple(
        BalanceRobustnessSummary(
            case_id=case.case_id,
            offset_deg=offset_deg,
            balance=simulate_balance_case(
                config,
                offset_deg,
                case,
                use_observer=use_observer,
                observer_config=observer_config,
                controller_implementation=controller_implementation,
            )[0],
        )
        for case in cases
        for offset_deg in signed_offsets_deg
    )


def load_balance_config(path):
    """Load the strict version-one YAML keys into an immutable configuration."""
    payload = yaml.safe_load(pathlib.Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise TypeError("balance configuration must be a mapping")
    known = {field.name for field in dataclasses.fields(BalanceEvaluationConfig)}
    unknown = set(payload) - known
    if unknown:
        raise ValueError(f"unknown balance configuration fields: {sorted(unknown)}")
    if "initial_offsets_deg" in payload:
        payload["initial_offsets_deg"] = tuple(payload["initial_offsets_deg"])
    config = BalanceEvaluationConfig(**payload)
    config.validate()
    return config


def load_balance_robustness_config(path):
    """Load strict version-one robustness YAML including nested case records."""
    payload = yaml.safe_load(pathlib.Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise TypeError("balance robustness configuration must be a mapping")
    known = {field.name for field in dataclasses.fields(BalanceRobustnessConfig)}
    unknown = set(payload) - known
    if unknown:
        raise ValueError(f"unknown robustness configuration fields: {sorted(unknown)}")
    raw_cases = payload.get("cases", [])
    if not isinstance(raw_cases, list):
        raise TypeError("robustness cases must be a list")
    case_fields = {field.name for field in dataclasses.fields(BalanceRobustnessCase)}
    cases = []
    for raw_case in raw_cases:
        if not isinstance(raw_case, dict):
            raise TypeError("each robustness case must be a mapping")
        unknown_case = set(raw_case) - case_fields
        if unknown_case:
            raise ValueError(f"unknown robustness case fields: {sorted(unknown_case)}")
        cases.append(BalanceRobustnessCase(**raw_case))
    config = BalanceRobustnessConfig(
        schema_version=payload.get("schema_version"),
        analysis_id=payload.get("analysis_id"),
        signed_offsets_deg=tuple(payload.get("signed_offsets_deg", ())),
        cases=tuple(cases),
    )
    config.validate()
    return config


def load_upright_observer_config(path):
    """Load strict version-one observer covariance tuning from YAML."""
    payload = yaml.safe_load(pathlib.Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise TypeError("upright observer configuration must be a mapping")
    known = {field.name for field in dataclasses.fields(UprightObserverConfig)}
    unknown = set(payload) - known
    if unknown:
        raise ValueError(f"unknown upright observer fields: {sorted(unknown)}")
    for name in (
        "process_covariance_diagonal",
        "measurement_covariance_diagonal",
    ):
        if name in payload:
            payload[name] = tuple(payload[name])
    config = UprightObserverConfig(**payload)
    config.validate()
    return config
