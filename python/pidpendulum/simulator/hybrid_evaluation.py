"""Run simulation-only downward swing-up through upright balance handoff.

The experiment composes capture-aware nonlinear energy shaping, hysteretic
CAPTURE dwell, and the reviewed position-observer LQR. It starts from downward
rest and uses the ordinary quantized sensor/estimator/backend pipeline. This is
analysis only: configuration cannot select physical I/O or authorize hardware.
"""

from __future__ import annotations

import dataclasses
import math
import pathlib

import numpy as np
import yaml

from pidpendulum.contracts import ControllerMode

from .backend import SimBackend
from .balance_design import (
    design_discrete_lqr,
    design_upright_observer,
    load_balance_plant_profile,
)
from .controllers import (
    CaptureAwareSwingUpController,
    ObserverLqrBalanceController,
    SwingUpBalanceController,
)
from .mechanics import PlantState, ReducedFurutaPlant
from .motor import (
    CharacterizedMotor,
    EffectiveDriveParameters,
    MotorParameters,
    QuasiStaticMotor,
)
from .runner import SimulationConfig, run_simulation
from .sensors import (
    NonlinearModelStateEstimator,
    QuantizedStateEstimator,
    SensorModel,
    SensorParameters,
)


@dataclasses.dataclass(frozen=True)
class HybridEvaluationConfig:
    """Versioned timing, swing-up, capture, balance, and acceptance settings."""

    schema_version: int = 1
    analysis_id: str = "hybrid-swing-up-balance-nominal-v1"
    plant_profile_path: str = "config/plant/restrained_decay_v1.yaml"
    drive_model: str = "ideal-v1"
    state_estimator: str = "nonlinear-model"
    duration_s: float = 15.0
    control_period_s: float = 0.005
    integration_step_s: float = 0.00025
    swing_energy_gain: float = 5.0
    far_target_energy_scale: float = 1.5
    near_target_energy_scale: float = 1.0
    energy_transition_angle_rad: float = math.radians(30.0)
    swing_maximum_duty: float = 0.4
    swing_maximum_duty_rate_per_s: float = 10.0
    startup_duty: float = 0.08
    startup_rate_threshold_rad_s: float = 0.03
    swing_arm_position_gain: float = 0.0
    swing_arm_velocity_gain: float = 0.0
    maximum_arm_velocity_rad_s: float = 15.0
    maximum_pendulum_velocity_rad_s: float = 27.0
    capture_entry_angle_rad: float = math.radians(15.0)
    capture_entry_pendulum_rate_rad_s: float = 1.0
    capture_entry_arm_rate_rad_s: float = 5.0
    capture_exit_angle_rad: float = math.radians(20.0)
    capture_exit_pendulum_rate_rad_s: float = 1.5
    capture_exit_arm_rate_rad_s: float = 7.0
    capture_dwell_ticks: int = 3
    capture_minimum_upright_lead_time_s: float = 0.0
    capture_brake_entry_angle_rad: float = 0.0
    capture_brake_entry_pendulum_rate_rad_s: float = 0.0
    capture_brake_entry_arm_rate_rad_s: float = 0.0
    capture_brake_exit_angle_rad: float = 0.0
    capture_brake_exit_pendulum_rate_rad_s: float = 0.0
    capture_brake_exit_arm_rate_rad_s: float = 0.0
    capture_brake_gain: float = 0.0
    capture_brake_maximum_duty: float = 0.0
    capture_brake_maximum_duty_rate_per_s: float = 0.0
    capture_brake_minimum_energy_scale: float = 0.0
    capture_coast_enabled: bool = False
    capture_coast_timeout_s: float = 0.0
    capture_coast_maximum_pendulum_rate_rad_s: float = 0.0
    capture_coast_maximum_arm_rate_rad_s: float = 0.0
    capture_energy_gain: float = 0.0
    balance_maximum_duty: float = 0.4
    balance_maximum_duty_rate_per_s: float = 20.0
    balance_pendulum_rate_gain_scale: float = 1.0
    balance_steady_pendulum_rate_gain_scale: float = 1.0
    balance_rate_gain_hold_s: float = 0.0
    balance_rate_gain_transition_s: float = 0.0
    maximum_peak_current_a: float = 1.0
    maximum_final_upright_error_rad: float = math.radians(1.0)
    minimum_balance_duration_s: float = 5.0

    def validate(self):
        """Reject unsupported, nonphysical, or inconsistent hybrid settings."""
        if (
            self.schema_version != 1
            or not self.analysis_id
            or not self.plant_profile_path
        ):
            raise ValueError("supported hybrid schema and analysis identity required")
        if self.state_estimator not in ("kinematic", "nonlinear-model"):
            raise ValueError(
                "hybrid state estimator must be kinematic or nonlinear-model"
            )
        if self.drive_model not in ("ideal-v1", "effective-characterized-v2"):
            raise ValueError("hybrid drive model identity is unsupported")
        positive = (
            self.duration_s,
            self.control_period_s,
            self.integration_step_s,
            self.swing_energy_gain,
            self.far_target_energy_scale,
            self.near_target_energy_scale,
            self.energy_transition_angle_rad,
            self.swing_maximum_duty,
            self.swing_maximum_duty_rate_per_s,
            self.startup_duty,
            self.startup_rate_threshold_rad_s,
            self.maximum_arm_velocity_rad_s,
            self.maximum_pendulum_velocity_rad_s,
            self.capture_entry_angle_rad,
            self.capture_entry_pendulum_rate_rad_s,
            self.capture_entry_arm_rate_rad_s,
            self.capture_exit_angle_rad,
            self.capture_exit_pendulum_rate_rad_s,
            self.capture_exit_arm_rate_rad_s,
            self.balance_maximum_duty,
            self.balance_maximum_duty_rate_per_s,
            self.balance_pendulum_rate_gain_scale,
            self.balance_steady_pendulum_rate_gain_scale,
            self.maximum_peak_current_a,
            self.maximum_final_upright_error_rad,
            self.minimum_balance_duration_s,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in positive):
            raise ValueError(
                "hybrid timing, authority, and boundaries must be positive"
            )
        if self.swing_arm_position_gain < 0.0 or self.swing_arm_velocity_gain < 0.0:
            raise ValueError("hybrid arm gains must be nonnegative")
        schedule_times = (
            self.balance_rate_gain_hold_s,
            self.balance_rate_gain_transition_s,
        )
        if any(not math.isfinite(value) or value < 0.0 for value in schedule_times):
            raise ValueError("balance rate-gain schedule times must be nonnegative")
        if self.capture_dwell_ticks < 1:
            raise ValueError("capture dwell must contain at least one release")
        if (
            not math.isfinite(self.capture_minimum_upright_lead_time_s)
            or self.capture_minimum_upright_lead_time_s < 0.0
        ):
            raise ValueError("capture lead time must be finite and nonnegative")
        if self.capture_coast_enabled:
            if (
                self.capture_brake_gain <= 0.0
                or not math.isfinite(self.capture_coast_timeout_s)
                or self.capture_coast_timeout_s <= 0.0
                or not math.isfinite(self.capture_coast_maximum_pendulum_rate_rad_s)
                or self.capture_coast_maximum_pendulum_rate_rad_s <= 0.0
                or not math.isfinite(self.capture_coast_maximum_arm_rate_rad_s)
                or self.capture_coast_maximum_arm_rate_rad_s <= 0.0
            ):
                raise ValueError(
                    "capture coast requires braking qualification and timeout"
                )
        elif any(
            value != 0.0
            for value in (
                self.capture_coast_timeout_s,
                self.capture_coast_maximum_pendulum_rate_rad_s,
                self.capture_coast_maximum_arm_rate_rad_s,
            )
        ):
            raise ValueError("disabled capture coast requires zero coast settings")
        if self.swing_maximum_duty > 1.0 or self.balance_maximum_duty > 1.0:
            raise ValueError("hybrid duty authority cannot exceed one")
        for entry, exit_value in (
            (self.capture_entry_angle_rad, self.capture_exit_angle_rad),
            (
                self.capture_entry_pendulum_rate_rad_s,
                self.capture_exit_pendulum_rate_rad_s,
            ),
            (self.capture_entry_arm_rate_rad_s, self.capture_exit_arm_rate_rad_s),
        ):
            if exit_value <= entry:
                raise ValueError("hybrid capture exit bounds must exceed entry bounds")
        for interval in (self.duration_s, self.control_period_s):
            ratio = interval / self.integration_step_s
            if not math.isclose(ratio, round(ratio), abs_tol=1e-12):
                raise ValueError("hybrid intervals must be integration-step multiples")


@dataclasses.dataclass(frozen=True)
class HybridSummary:
    """Mode outcome, transition times, final error, and safety-relevant extrema."""

    final_mode: str
    aborted: bool
    first_capture_time_s: float | None
    balance_entry_time_s: float | None
    balance_duration_s: float
    final_upright_error_rad: float
    peak_abs_duty: float
    peak_abs_modeled_current_a: float
    peak_abs_arm_velocity_rad_s: float
    peak_abs_pendulum_velocity_rad_s: float
    mode_transition_count: int
    accepted: bool


@dataclasses.dataclass(frozen=True)
class HybridRobustnessCase:
    """One fixed-controller plant, drive, sensor, delay, or release perturbation."""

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
    dead_zone_center_rad: float = -0.359758253922
    dead_zone_width_rad: float = 0.220592509606
    dropout_period_samples: int = 0
    dropout_duration_samples: int = 0
    dropout_start_sample: int = 101
    observation_delay_ticks: int = 0
    initial_pendulum_angle_rad: float = 0.0
    initial_arm_rate_rad_s: float = 0.0
    initial_pendulum_rate_rad_s: float = 0.0

    def validate(self):
        """Reject unnamed, nonphysical, nonfinite, or inconsistent cases."""
        if not self.case_id:
            raise ValueError("hybrid robustness case identity is required")
        positive = (
            self.arm_inertia_scale,
            self.pendulum_inertia_scale,
            self.pendulum_mass_scale,
            self.arm_friction_scale,
            self.pendulum_friction_scale,
            self.motor_torque_scale,
            self.motor_resistance_scale,
            self.bus_voltage_v,
            self.dead_zone_width_rad,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in positive):
            raise ValueError("hybrid robustness scales and bounds must be positive")
        if self.dead_zone_width_rad >= 2.0 * math.pi:
            raise ValueError("hybrid sensor dead zone must be below one revolution")
        if self.sensor_noise_peak_counts < 0 or self.observation_delay_ticks < 0:
            raise ValueError("hybrid noise and delay must be nonnegative")
        if self.dropout_period_samples < 0 or self.dropout_duration_samples < 0:
            raise ValueError("hybrid dropout schedule must be nonnegative")
        if self.dropout_period_samples == 0 and self.dropout_duration_samples:
            raise ValueError("hybrid dropout duration requires a period")
        if self.dropout_period_samples and (
            self.dropout_duration_samples >= self.dropout_period_samples
        ):
            raise ValueError("hybrid dropout duration must be shorter than period")
        if self.dropout_start_sample < 1:
            raise ValueError("hybrid dropout start must be positive")
        finite = (
            self.dead_zone_center_rad,
            self.initial_pendulum_angle_rad,
            self.initial_arm_rate_rad_s,
            self.initial_pendulum_rate_rad_s,
        )
        if any(not math.isfinite(value) for value in finite):
            raise ValueError("hybrid angles and initial rates must be finite")


@dataclasses.dataclass(frozen=True)
class HybridRobustnessConfig:
    """Versioned deterministic cases for one complete hybrid sweep."""

    schema_version: int
    analysis_id: str
    cases: tuple

    def validate(self):
        """Require supported identity plus unique, valid case identities."""
        if self.schema_version != 1 or not self.analysis_id:
            raise ValueError("supported hybrid robustness identity required")
        identities = [case.case_id for case in self.cases]
        if not identities or len(identities) != len(set(identities)):
            raise ValueError("unique hybrid robustness cases are required")
        for case in self.cases:
            case.validate()


@dataclasses.dataclass(frozen=True)
class HybridRobustnessSummary:
    """Stable case identity paired with its ordinary hybrid outcome metrics."""

    case_id: str
    hybrid: HybridSummary


class _DelayedHybridController:
    """Delay complete estimates while exposing hybrid diagnostics to analysis."""

    def __init__(self, controller, delay_ticks):
        self.controller = controller
        self.delay_ticks = delay_ticks
        self.controller_id = f"{controller.controller_id}-delay-{delay_ticks}"
        self._queue = []

    def reset(self):
        """Clear queued estimates and reset the complete hybrid controller."""
        self._queue.clear()
        self.controller.reset()

    def step(self, state, dt_s):
        """Request STANDBY while filling, then use the delayed estimate."""
        from pidpendulum.contracts import Action

        self._queue.append(state)
        if len(self._queue) <= self.delay_ticks:
            return Action()
        return self.controller.step(self._queue.pop(0), dt_s)

    def __getattr__(self, name):
        """Expose mode history, transition times, and abort state read-only."""
        return getattr(self.controller, name)


class _BusVoltageNormalizedController:
    """Mirror the native final limiter's live-bus duty conversion in simulation."""

    def __init__(
        self,
        controller,
        measured_bus_voltage_v,
        nominal_bus_voltage_v=7.4,
        maximum_duty=0.4,
        maximum_duty_rate_per_s=20.0,
    ):
        self.controller = controller
        self.measured_bus_voltage_v = measured_bus_voltage_v
        self.nominal_bus_voltage_v = nominal_bus_voltage_v
        self.maximum_duty = maximum_duty
        self.maximum_duty_rate_per_s = maximum_duty_rate_per_s
        self._previous_duty = 0.0

    def reset(self):
        """Reset both the hybrid law and final physical-duty slew history."""
        self.controller.reset()
        self._previous_duty = 0.0

    def step(self, state, dt_s):
        """Convert nominal duty to equal voltage at the simulated physical bus."""
        from pidpendulum.contracts import Action, BridgeMode

        requested = self.controller.step(state, dt_s)
        if requested.bridge_mode is not BridgeMode.DRIVE:
            self._previous_duty = 0.0
            return requested
        normalized = (
            requested.duty * self.nominal_bus_voltage_v / self.measured_bus_voltage_v
        )
        bounded = max(-self.maximum_duty, min(self.maximum_duty, normalized))
        maximum_change = self.maximum_duty_rate_per_s * dt_s
        duty = max(
            self._previous_duty - maximum_change,
            min(self._previous_duty + maximum_change, bounded),
        )
        self._previous_duty = duty
        return Action(bridge_mode=BridgeMode.DRIVE, duty=duty)

    def __getattr__(self, name):
        """Expose hybrid mode, timing, and abort diagnostics unchanged."""
        return getattr(self.controller, name)


def _build_controller(
    config,
    observer_config,
    controller_implementation,
    plant_parameters,
    plant_profile_id,
    bus_voltage_v=7.4,
    effective_drive_parameters=None,
):
    """Construct hybrid children from one reviewed plant/control design."""
    design = design_discrete_lqr(
        plant_parameters=plant_parameters,
        sample_period_s=config.control_period_s,
        plant_profile_id=plant_profile_id,
        effective_drive_parameters=effective_drive_parameters,
    )
    observer = design_upright_observer(
        design,
        observer_config.process_covariance_diagonal,
        observer_config.measurement_covariance_diagonal,
    )
    gain_voltage = np.asarray(design.gain_voltage, dtype=float).copy()
    # This versioned multiplier mirrors the deployed physical profile without
    # changing the underlying LQR design artifact or its other three gains.
    gain_voltage[3] *= config.balance_pendulum_rate_gain_scale
    balance_settings = {
        "gain_voltage": tuple(gain_voltage),
        "discrete_a": design.discrete_a,
        "discrete_b_voltage": design.discrete_b_voltage,
        "correction_gain": observer.correction_gain,
        "sample_period_s": config.control_period_s,
        "bus_voltage_v": bus_voltage_v,
        "maximum_duty": config.balance_maximum_duty,
        "maximum_duty_rate_per_s": config.balance_maximum_duty_rate_per_s,
        "maximum_arm_velocity_rad_s": config.maximum_arm_velocity_rad_s,
        "maximum_pendulum_velocity_rad_s": (config.maximum_pendulum_velocity_rad_s),
        "positive_coulomb_compensation_v": (
            effective_drive_parameters.positive_drive_coulomb_rad_s2
            / effective_drive_parameters.positive_gain_rad_s2_per_v_duty
            if effective_drive_parameters is not None
            else 0.0
        ),
        "negative_coulomb_compensation_v": (
            effective_drive_parameters.negative_drive_coulomb_rad_s2
            / effective_drive_parameters.negative_gain_rad_s2_per_v_duty
            if effective_drive_parameters is not None
            else 0.0
        ),
        "pendulum_measurement_sign": 1,
        "steady_pendulum_rate_gain_ratio": (
            config.balance_steady_pendulum_rate_gain_scale
            / config.balance_pendulum_rate_gain_scale
        ),
        "rate_gain_hold_s": config.balance_rate_gain_hold_s,
        "rate_gain_transition_s": config.balance_rate_gain_transition_s,
    }
    swing_settings = {
        "pendulum_mass_kg": plant_parameters.pendulum_mass_kg,
        "pendulum_com_m": plant_parameters.pendulum_com_m,
        "pendulum_inertia_kg_m2": plant_parameters.pendulum_pivot_inertia_kg_m2,
        "gravity_m_s2": plant_parameters.gravity_m_s2,
        "energy_gain": config.swing_energy_gain,
        "arm_position_gain": config.swing_arm_position_gain,
        "arm_velocity_gain": config.swing_arm_velocity_gain,
        "maximum_duty": config.swing_maximum_duty,
        "maximum_duty_rate_per_s": config.swing_maximum_duty_rate_per_s,
        "startup_duty": config.startup_duty,
        "startup_rate_threshold_rad_s": config.startup_rate_threshold_rad_s,
        "maximum_arm_velocity_rad_s": config.maximum_arm_velocity_rad_s,
        "maximum_pendulum_velocity_rad_s": (config.maximum_pendulum_velocity_rad_s),
        "far_target_energy_scale": config.far_target_energy_scale,
        "near_target_energy_scale": config.near_target_energy_scale,
        "energy_transition_angle_rad": config.energy_transition_angle_rad,
    }
    hybrid_settings = {
        "capture_entry_angle_rad": config.capture_entry_angle_rad,
        "capture_entry_pendulum_rate_rad_s": (config.capture_entry_pendulum_rate_rad_s),
        "capture_entry_arm_rate_rad_s": config.capture_entry_arm_rate_rad_s,
        "capture_exit_angle_rad": config.capture_exit_angle_rad,
        "capture_exit_pendulum_rate_rad_s": (config.capture_exit_pendulum_rate_rad_s),
        "capture_exit_arm_rate_rad_s": config.capture_exit_arm_rate_rad_s,
        "capture_dwell_ticks": config.capture_dwell_ticks,
        "capture_minimum_upright_lead_time_s": (
            config.capture_minimum_upright_lead_time_s
        ),
    }
    brake_names = (
        "capture_brake_entry_angle_rad",
        "capture_brake_entry_pendulum_rate_rad_s",
        "capture_brake_entry_arm_rate_rad_s",
        "capture_brake_exit_angle_rad",
        "capture_brake_exit_pendulum_rate_rad_s",
        "capture_brake_exit_arm_rate_rad_s",
        "capture_brake_gain",
        "capture_brake_maximum_duty",
        "capture_brake_maximum_duty_rate_per_s",
        "capture_brake_minimum_energy_scale",
        "capture_coast_enabled",
        "capture_coast_timeout_s",
        "capture_coast_maximum_pendulum_rate_rad_s",
        "capture_coast_maximum_arm_rate_rad_s",
    )
    brake_settings = {name: getattr(config, name) for name in brake_names}
    if controller_implementation == "python":
        capture_energy_settings = dict(swing_settings)
        capture_energy_settings.update(
            energy_gain=config.capture_energy_gain,
            maximum_duty=config.capture_brake_maximum_duty,
            maximum_duty_rate_per_s=config.capture_brake_maximum_duty_rate_per_s,
            startup_duty=0.0,
            far_target_energy_scale=1.0,
            near_target_energy_scale=1.0,
        )
        capture_energy = (
            CaptureAwareSwingUpController(**capture_energy_settings)
            if config.capture_energy_gain > 0.0
            else None
        )
        return SwingUpBalanceController(
            swing_up=CaptureAwareSwingUpController(**swing_settings),
            balance=ObserverLqrBalanceController(**balance_settings),
            capture_energy=capture_energy,
            controller_id="hybrid-sim-python-balance-v1",
            **hybrid_settings,
            **brake_settings,
        )
    if controller_implementation == "native":
        from pidpendulum.native_controller import NativeSwingUpBalanceController

        return NativeSwingUpBalanceController(
            swing_settings=swing_settings,
            balance_settings=balance_settings,
            **hybrid_settings,
            **brake_settings,
        )
    raise ValueError("hybrid implementation must be 'python' or 'native'")


def run_hybrid_evaluation(
    config,
    observer_config,
    controller_implementation="python",
    robustness_case=None,
):
    """Run downward-to-balance simulation and return summary, result, and modes."""
    config.validate()
    observer_config.validate()
    case = robustness_case or HybridRobustnessCase(case_id="nominal")
    case.validate()
    nominal_plant, plant_profile_id = load_balance_plant_profile(
        config.plant_profile_path
    )
    effective_drive = config.drive_model == "effective-characterized-v2"
    plant_parameters = dataclasses.replace(
        nominal_plant,
        arm_inertia_kg_m2=nominal_plant.arm_inertia_kg_m2 * case.arm_inertia_scale,
        pendulum_pivot_inertia_kg_m2=(
            nominal_plant.pendulum_pivot_inertia_kg_m2 * case.pendulum_inertia_scale
        ),
        pendulum_mass_kg=nominal_plant.pendulum_mass_kg * case.pendulum_mass_scale,
        arm_viscous_friction_n_m_s=(
            0.0
            if effective_drive
            else nominal_plant.arm_viscous_friction_n_m_s * case.arm_friction_scale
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
    effective_parameters = None
    if effective_drive:
        nominal_effective = EffectiveDriveParameters()
        effective_parameters = dataclasses.replace(
            nominal_effective,
            positive_gain_rad_s2_per_v_duty=(
                nominal_effective.positive_gain_rad_s2_per_v_duty
                * case.motor_torque_scale
            ),
            negative_gain_rad_s2_per_v_duty=(
                nominal_effective.negative_gain_rad_s2_per_v_duty
                * case.motor_torque_scale
            ),
            drive_decay_per_s=(
                nominal_effective.drive_decay_per_s * case.arm_friction_scale
            ),
            positive_drive_coulomb_rad_s2=(
                nominal_effective.positive_drive_coulomb_rad_s2
                * case.arm_friction_scale
            ),
            negative_drive_coulomb_rad_s2=(
                nominal_effective.negative_drive_coulomb_rad_s2
                * case.arm_friction_scale
            ),
        )
    sensor_parameters = SensorParameters(
        pendulum_track_start_rad=(
            -case.dead_zone_center_rad + 0.5 * case.dead_zone_width_rad
        ),
        pendulum_electrical_span_rad=(2.0 * math.pi - case.dead_zone_width_rad),
        pendulum_sign=-1,
        slip_ring_noise_peak_counts=case.sensor_noise_peak_counts,
        slip_ring_dropout_period_samples=case.dropout_period_samples,
        slip_ring_dropout_duration_samples=case.dropout_duration_samples,
        slip_ring_dropout_start_sample=case.dropout_start_sample,
    )
    base_controller = _build_controller(
        config,
        observer_config,
        controller_implementation,
        nominal_plant,
        plant_profile_id,
        7.4,
        effective_parameters,
    )
    delayed_controller = _DelayedHybridController(
        base_controller, case.observation_delay_ticks
    )
    controller = _BusVoltageNormalizedController(
        delayed_controller,
        measured_bus_voltage_v=case.bus_voltage_v,
        nominal_bus_voltage_v=7.4,
        maximum_duty=config.balance_maximum_duty,
        maximum_duty_rate_per_s=config.balance_maximum_duty_rate_per_s,
    )
    if config.state_estimator == "nonlinear-model":
        estimator = NonlinearModelStateEstimator(
            sensor_parameters=sensor_parameters,
            plant_parameters=plant_parameters,
            motor_parameters=motor_parameters,
            effective_drive_parameters=effective_parameters,
        )
    else:
        estimator = QuantizedStateEstimator(sensor_parameters)
    simulation_motor = (
        CharacterizedMotor(effective_parameters, motor_parameters)
        if effective_parameters is not None
        else QuasiStaticMotor(motor_parameters)
    )
    result = run_simulation(
        SimBackend(
            plant=ReducedFurutaPlant(
                parameters=plant_parameters,
                initial_state=PlantState(
                    pendulum_position_rad=case.initial_pendulum_angle_rad,
                    arm_velocity_rad_s=case.initial_arm_rate_rad_s,
                    pendulum_velocity_rad_s=case.initial_pendulum_rate_rad_s,
                ),
            ),
            motor=simulation_motor,
            sensors=SensorModel(sensor_parameters),
            integration_step_s=config.integration_step_s,
        ),
        controller=controller,
        estimator=estimator,
        config=SimulationConfig(
            duration_s=config.duration_s,
            control_period_s=config.control_period_s,
            visualization_period_s=config.control_period_s,
        ),
    )
    final_angle = result.records[-1].true_state.pendulum_position_rad
    final_error = abs(
        math.atan2(math.sin(final_angle - math.pi), math.cos(final_angle - math.pi))
    )
    balance_duration_s = (
        config.duration_s - controller.balance_entry_time_s
        if controller.balance_entry_time_s is not None
        else 0.0
    )
    modes = tuple(controller.mode_history)
    transitions = sum(first is not second for first, second in zip(modes, modes[1:]))
    peak_current = max(abs(record.motor_current_a) for record in result.records)
    accepted = (
        controller.mode is ControllerMode.BALANCE
        and not controller.aborted
        and balance_duration_s >= config.minimum_balance_duration_s
        and final_error <= config.maximum_final_upright_error_rad
        and peak_current < config.maximum_peak_current_a
    )
    summary = HybridSummary(
        final_mode=controller.mode.name,
        aborted=controller.aborted,
        first_capture_time_s=controller.first_capture_time_s,
        balance_entry_time_s=controller.balance_entry_time_s,
        balance_duration_s=balance_duration_s,
        final_upright_error_rad=final_error,
        peak_abs_duty=max(abs(record.applied_action.duty) for record in result.records),
        peak_abs_modeled_current_a=peak_current,
        peak_abs_arm_velocity_rad_s=max(
            abs(record.true_state.arm_velocity_rad_s) for record in result.records
        ),
        peak_abs_pendulum_velocity_rad_s=max(
            abs(record.true_state.pendulum_velocity_rad_s) for record in result.records
        ),
        mode_transition_count=transitions,
        accepted=accepted,
    )
    return summary, result, modes


def run_hybrid_robustness_evaluation(
    config,
    observer_config,
    robustness_config,
    controller_implementation="python",
):
    """Run every fixed-controller hybrid case in stable configured order."""
    robustness_config.validate()
    return tuple(
        HybridRobustnessSummary(
            case_id=case.case_id,
            hybrid=run_hybrid_evaluation(
                config,
                observer_config,
                controller_implementation,
                case,
            )[0],
        )
        for case in robustness_config.cases
    )


def load_hybrid_config(path):
    """Load strict version-one hybrid YAML into an immutable configuration."""
    payload = yaml.safe_load(pathlib.Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise TypeError("hybrid configuration must be a mapping")
    known = {field.name for field in dataclasses.fields(HybridEvaluationConfig)}
    unknown = set(payload) - known
    if unknown:
        raise ValueError(f"unknown hybrid configuration fields: {sorted(unknown)}")
    config = HybridEvaluationConfig(**payload)
    config.validate()
    return config


def load_hybrid_robustness_config(path):
    """Load strict version-one robustness YAML with nested case records."""
    payload = yaml.safe_load(pathlib.Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise TypeError("hybrid robustness configuration must be a mapping")
    known = {field.name for field in dataclasses.fields(HybridRobustnessConfig)}
    unknown = set(payload) - known
    if unknown:
        raise ValueError(f"unknown hybrid robustness fields: {sorted(unknown)}")
    raw_cases = payload.get("cases")
    if not isinstance(raw_cases, list):
        raise TypeError("hybrid robustness cases must be a list")
    case_fields = {field.name for field in dataclasses.fields(HybridRobustnessCase)}
    cases = []
    for raw_case in raw_cases:
        if not isinstance(raw_case, dict):
            raise TypeError("each hybrid robustness case must be a mapping")
        unknown_case = set(raw_case) - case_fields
        if unknown_case:
            raise ValueError(f"unknown hybrid case fields: {sorted(unknown_case)}")
        cases.append(HybridRobustnessCase(**raw_case))
    selected = HybridRobustnessConfig(
        schema_version=payload.get("schema_version"),
        analysis_id=payload.get("analysis_id"),
        cases=tuple(cases),
    )
    selected.validate()
    return selected
