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

import yaml

from pidpendulum.contracts import ControllerMode

from .backend import SimBackend
from .balance_design import design_discrete_lqr, design_upright_observer
from .controllers import (
    CaptureAwareSwingUpController,
    ObserverLqrBalanceController,
    SwingUpBalanceController,
)
from .mechanics import ReducedFurutaPlant
from .runner import SimulationConfig, run_simulation


@dataclasses.dataclass(frozen=True)
class HybridEvaluationConfig:
    """Versioned timing, swing-up, capture, balance, and acceptance settings."""

    schema_version: int = 1
    analysis_id: str = "hybrid-swing-up-balance-nominal-v1"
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
    capture_entry_angle_rad: float = math.radians(15.0)
    capture_entry_pendulum_rate_rad_s: float = 1.0
    capture_entry_arm_rate_rad_s: float = 5.0
    capture_exit_angle_rad: float = math.radians(20.0)
    capture_exit_pendulum_rate_rad_s: float = 1.5
    capture_exit_arm_rate_rad_s: float = 7.0
    capture_dwell_ticks: int = 3
    balance_maximum_duty: float = 0.4
    balance_maximum_duty_rate_per_s: float = 20.0
    maximum_peak_current_a: float = 1.0
    maximum_final_upright_error_rad: float = math.radians(1.0)
    minimum_balance_duration_s: float = 5.0

    def validate(self):
        """Reject unsupported, nonphysical, or inconsistent hybrid settings."""
        if self.schema_version != 1 or not self.analysis_id:
            raise ValueError("supported hybrid schema and analysis identity required")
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
            self.capture_entry_angle_rad,
            self.capture_entry_pendulum_rate_rad_s,
            self.capture_entry_arm_rate_rad_s,
            self.capture_exit_angle_rad,
            self.capture_exit_pendulum_rate_rad_s,
            self.capture_exit_arm_rate_rad_s,
            self.balance_maximum_duty,
            self.balance_maximum_duty_rate_per_s,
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
        if self.capture_dwell_ticks < 1:
            raise ValueError("capture dwell must contain at least one release")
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


def _build_controller(config, observer_config, controller_implementation):
    """Construct hybrid children from one reviewed plant/control design."""
    design = design_discrete_lqr(sample_period_s=config.control_period_s)
    observer = design_upright_observer(
        design,
        observer_config.process_covariance_diagonal,
        observer_config.measurement_covariance_diagonal,
    )
    balance_settings = {
        "gain_voltage": design.gain_voltage,
        "discrete_a": design.discrete_a,
        "discrete_b_voltage": design.discrete_b_voltage,
        "correction_gain": observer.correction_gain,
        "sample_period_s": config.control_period_s,
        "maximum_duty": config.balance_maximum_duty,
        "maximum_duty_rate_per_s": config.balance_maximum_duty_rate_per_s,
    }
    if controller_implementation == "python":
        balance = ObserverLqrBalanceController(**balance_settings)
    elif controller_implementation == "native":
        from pidpendulum.native_controller import NativeObserverLqrBalanceController

        balance = NativeObserverLqrBalanceController(**balance_settings)
    else:
        raise ValueError("hybrid balance implementation must be 'python' or 'native'")
    swing = CaptureAwareSwingUpController(
        energy_gain=config.swing_energy_gain,
        arm_position_gain=config.swing_arm_position_gain,
        arm_velocity_gain=config.swing_arm_velocity_gain,
        maximum_duty=config.swing_maximum_duty,
        maximum_duty_rate_per_s=config.swing_maximum_duty_rate_per_s,
        startup_duty=config.startup_duty,
        startup_rate_threshold_rad_s=config.startup_rate_threshold_rad_s,
        maximum_arm_velocity_rad_s=config.maximum_arm_velocity_rad_s,
        far_target_energy_scale=config.far_target_energy_scale,
        near_target_energy_scale=config.near_target_energy_scale,
        energy_transition_angle_rad=config.energy_transition_angle_rad,
    )
    return SwingUpBalanceController(
        swing_up=swing,
        balance=balance,
        capture_entry_angle_rad=config.capture_entry_angle_rad,
        capture_entry_pendulum_rate_rad_s=(config.capture_entry_pendulum_rate_rad_s),
        capture_entry_arm_rate_rad_s=config.capture_entry_arm_rate_rad_s,
        capture_exit_angle_rad=config.capture_exit_angle_rad,
        capture_exit_pendulum_rate_rad_s=config.capture_exit_pendulum_rate_rad_s,
        capture_exit_arm_rate_rad_s=config.capture_exit_arm_rate_rad_s,
        capture_dwell_ticks=config.capture_dwell_ticks,
        controller_id=f"hybrid-sim-{controller_implementation}-balance-v1",
    )


def run_hybrid_evaluation(config, observer_config, controller_implementation="python"):
    """Run downward-to-balance simulation and return summary, result, and modes."""
    config.validate()
    observer_config.validate()
    controller = _build_controller(config, observer_config, controller_implementation)
    result = run_simulation(
        SimBackend(
            plant=ReducedFurutaPlant(),
            integration_step_s=config.integration_step_s,
        ),
        controller=controller,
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
