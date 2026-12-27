"""Bounded short-horizon command search for simulation-only capture design.

This module is deliberately independent of the hybrid mode manager. It rolls
the validated nonlinear candidate model forward under a small, deterministic
set of constant-duty trajectories and returns the lowest-cost action.
Keeping this first slice pure makes recorded-state replay, unit testing, and a
later fixed-size C++ port possible before it receives actuator authority.
"""

from __future__ import annotations

import dataclasses
import math

from pidpendulum.contracts import Action, BridgeMode
from pidpendulum.simulator.balance_design import load_balance_plant_profile
from pidpendulum.simulator.mechanics import PlantState, ReducedFurutaPlant
from pidpendulum.simulator.motor import CharacterizedMotor, MotorParameters


@dataclasses.dataclass(frozen=True)
class PredictiveCaptureConfig:
    """Finite search grid, integration timing, and normalized terminal costs."""

    horizon_s: float = 0.20
    integration_step_s: float = 0.005
    control_period_s: float = 0.005
    maximum_duty_rate_per_s: float = 20.0
    duty_candidates: tuple[float, ...] = (-0.20, -0.10, 0.0, 0.10, 0.20)
    upright_angle_scale_rad: float = math.radians(12.0)
    pendulum_rate_scale_rad_s: float = 1.5
    arm_rate_scale_rad_s: float = 1.0
    arm_excursion_scale_rad: float = math.radians(20.0)
    angle_weight: float = 8.0
    pendulum_rate_weight: float = 4.0
    arm_rate_weight: float = 2.0
    arm_excursion_weight: float = 0.5
    duty_weight: float = 0.10
    duty_change_weight: float = 0.05
    capture_violation_weight: float = 0.0
    include_midpoint_reversal: bool = True

    def validate(self):
        """Reject grids or weights that violate deterministic search bounds."""
        if (
            not math.isfinite(self.horizon_s)
            or not math.isfinite(self.integration_step_s)
            or self.horizon_s <= 0.0
            or self.integration_step_s <= 0.0
            or not math.isclose(
                self.horizon_s / self.integration_step_s,
                round(self.horizon_s / self.integration_step_s),
                abs_tol=1e-12,
            )
        ):
            raise ValueError("horizon must contain exact integration steps")
        if not self.duty_candidates or tuple(sorted(set(self.duty_candidates))) != (
            self.duty_candidates
        ):
            raise ValueError("duty candidates must be unique and increasing")
        if any(
            not math.isfinite(value) or abs(value) > 1.0
            for value in self.duty_candidates
        ):
            raise ValueError("duty candidates must be finite normalized commands")
        scales = (
            self.upright_angle_scale_rad,
            self.pendulum_rate_scale_rad_s,
            self.arm_rate_scale_rad_s,
            self.arm_excursion_scale_rad,
            self.control_period_s,
            self.maximum_duty_rate_per_s,
        )
        weights = (
            self.angle_weight,
            self.pendulum_rate_weight,
            self.arm_rate_weight,
            self.arm_excursion_weight,
            self.duty_weight,
            self.duty_change_weight,
            self.capture_violation_weight,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in scales):
            raise ValueError("terminal normalization scales must be positive")
        if any(not math.isfinite(value) or value < 0.0 for value in weights):
            raise ValueError("capture cost weights must be nonnegative")


@dataclasses.dataclass(frozen=True)
class PredictiveCaptureResult:
    """Selected first action plus reviewable predicted sequence and terminal state."""

    action: Action
    duty_sequence: tuple[float, ...]
    terminal_state: PlantState
    cost: float


@dataclasses.dataclass(frozen=True)
class PredictiveCaptureEnsembleResult:
    """Selected first action and the worst-case fixed-model predictions."""

    action: Action
    duty_sequence: tuple[float, ...]
    terminal_states: tuple[PlantState, ...]
    member_costs: tuple[float, ...]
    worst_cost: float


class PredictiveCaptureOptimizer:
    """Exhaustively rank a fixed constant-duty grid on the candidate plant."""

    def __init__(
        self,
        config=None,
        plant_profile="config/plant/capture_coast_inertia_candidate_v1.yaml",
    ):
        self.config = config or PredictiveCaptureConfig()
        self.config.validate()
        self.plant_parameters, self.plant_profile_id = load_balance_plant_profile(
            plant_profile
        )

    @staticmethod
    def _upright_error(angle_rad):
        """Return shortest signed pendulum error from upright."""
        return math.atan2(math.sin(angle_rad - math.pi), math.cos(angle_rad - math.pi))

    def _terminal_cost(self, initial, terminal, duties):
        """Score the LQR handoff box, arm displacement, and command activity."""
        c = self.config
        normalized_limits = (
            abs(self._upright_error(terminal.pendulum_position_rad))
            / c.upright_angle_scale_rad,
            abs(terminal.pendulum_velocity_rad_s) / c.pendulum_rate_scale_rad_s,
            abs(terminal.arm_velocity_rad_s) / c.arm_rate_scale_rad_s,
        )
        capture_violation = sum(
            max(0.0, value - 1.0) ** 2 for value in normalized_limits
        )
        return (
            c.capture_violation_weight * capture_violation
            + c.angle_weight
            * (
                self._upright_error(terminal.pendulum_position_rad)
                / c.upright_angle_scale_rad
            )
            ** 2
            + c.pendulum_rate_weight
            * (terminal.pendulum_velocity_rad_s / c.pendulum_rate_scale_rad_s) ** 2
            + c.arm_rate_weight
            * (terminal.arm_velocity_rad_s / c.arm_rate_scale_rad_s) ** 2
            + c.arm_excursion_weight
            * (
                (terminal.arm_position_rad - initial.arm_position_rad)
                / c.arm_excursion_scale_rad
            )
            ** 2
            + c.duty_weight * sum(duty**2 for duty in duties) / len(duties)
            + c.duty_change_weight
            * sum(
                (duties[index] - duties[index - 1]) ** 2
                for index in range(1, len(duties))
            )
        )

    def _predict_with_parameters(
        self, initial, duties, battery_voltage_v, plant_parameters
    ):
        """Integrate one constant zero-order-held candidate command."""
        plant = ReducedFurutaPlant(plant_parameters, initial)
        motor = CharacterizedMotor(
            electrical_parameters=dataclasses.replace(
                MotorParameters(), bus_voltage_v=battery_voltage_v
            )
        )
        stage_steps = round(
            self.config.horizon_s / (len(duties) * self.config.integration_step_s)
        )
        for duty in duties:
            action = Action(bridge_mode=BridgeMode.DRIVE, duty=duty)
            for _ in range(stage_steps):
                plant.step_rk4(
                    self.config.integration_step_s,
                    lambda velocity, selected=action: (
                        motor.evaluate(selected, velocity).arm_torque_n_m
                    ),
                )
        return plant.state

    def _predict(self, initial, duties, battery_voltage_v):
        """Integrate one candidate on the optimizer's nominal plant."""
        return self._predict_with_parameters(
            initial, duties, battery_voltage_v, self.plant_parameters
        )

    def optimize(self, state, battery_voltage_v=7.4, previous_duty=0.0):
        """Return the deterministic minimum-cost first action for one state."""
        if not isinstance(state, PlantState):
            raise TypeError("predictive capture requires a PlantState")
        values = (*dataclasses.astuple(state), battery_voltage_v, previous_duty)
        if (
            any(not math.isfinite(value) for value in values)
            or battery_voltage_v <= 0.0
            or abs(previous_duty) > 1.0
        ):
            raise ValueError("capture state and battery voltage must be finite")
        best = None
        maximum_change = (
            self.config.maximum_duty_rate_per_s * self.config.control_period_s
        )
        for duty in self.config.duty_candidates:
            if abs(duty - previous_duty) > maximum_change + 1e-12:
                continue
            sequences = [(duty,)]
            if self.config.include_midpoint_reversal and duty != 0.0:
                sequences.append((duty, -duty))
            for duties in sequences:
                terminal = self._predict(state, duties, battery_voltage_v)
                cost = self._terminal_cost(state, terminal, duties)
                candidate = (cost, duties, terminal)
                if best is None or candidate[:2] < best[:2]:
                    best = candidate
        if best is None:
            raise ValueError("duty grid has no command reachable under slew limit")
        cost, duties, terminal = best
        action = Action(bridge_mode=BridgeMode.DRIVE, duty=duties[0])
        return PredictiveCaptureResult(action, duties, terminal, cost)


class PredictiveCaptureEnsembleOptimizer(PredictiveCaptureOptimizer):
    """Choose one bounded action by its worst fixed-plant terminal cost."""

    def __init__(
        self,
        config=None,
        plant_profile="config/plant/capture_coast_inertia_candidate_v1.yaml",
        pendulum_inertia_scales=(0.9, 1.0, 1.1),
    ):
        super().__init__(config, plant_profile)
        if not pendulum_inertia_scales or any(
            not math.isfinite(scale) or scale <= 0.0
            for scale in pendulum_inertia_scales
        ):
            raise ValueError("ensemble inertia scales must be finite and positive")
        self.pendulum_inertia_scales = tuple(pendulum_inertia_scales)
        self.plant_ensemble = tuple(
            dataclasses.replace(
                self.plant_parameters,
                pendulum_pivot_inertia_kg_m2=(
                    scale * self.plant_parameters.pendulum_pivot_inertia_kg_m2
                ),
            )
            for scale in self.pendulum_inertia_scales
        )

    def optimize(self, state, battery_voltage_v=7.4, previous_duty=0.0):
        """Return the slew-reachable action minimizing worst-member cost."""
        if not isinstance(state, PlantState):
            raise TypeError("predictive capture requires a PlantState")
        values = (*dataclasses.astuple(state), battery_voltage_v, previous_duty)
        if (
            any(not math.isfinite(value) for value in values)
            or battery_voltage_v <= 0.0
            or abs(previous_duty) > 1.0
        ):
            raise ValueError("capture state and battery voltage must be finite")
        maximum_change = (
            self.config.maximum_duty_rate_per_s * self.config.control_period_s
        )
        best = None
        for duty in self.config.duty_candidates:
            if abs(duty - previous_duty) > maximum_change + 1e-12:
                continue
            sequences = [(duty,)]
            if self.config.include_midpoint_reversal and duty != 0.0:
                sequences.append((duty, -duty))
            for duties in sequences:
                terminals = tuple(
                    self._predict_with_parameters(
                        state, duties, battery_voltage_v, parameters
                    )
                    for parameters in self.plant_ensemble
                )
                costs = tuple(
                    self._terminal_cost(state, terminal, duties)
                    for terminal in terminals
                )
                candidate = (max(costs), duties, terminals, costs)
                if best is None or candidate[:2] < best[:2]:
                    best = candidate
        if best is None:
            raise ValueError("duty grid has no command reachable under slew limit")
        worst_cost, duties, terminals, costs = best
        return PredictiveCaptureEnsembleResult(
            Action(bridge_mode=BridgeMode.DRIVE, duty=duties[0]),
            duties,
            terminals,
            costs,
            worst_cost,
        )
