"""Deterministic multirate scheduler for simulation experiments.

Plant integration runs inside ``SimBackend`` at its smaller fixed step. This
runner releases sensor acquisition and control at ``control_period_s``, records
every control release, and precomputes a lower-rate visualization schedule.
There is no wall-clock access or sleeping: all timestamps are virtual time.
"""

import dataclasses

from pidpendulum.contracts import Action

from .controllers import DisabledController
from .sensors import QuantizedStateEstimator


@dataclasses.dataclass(frozen=True)
class SimulationConfig:
    """Rates, duration, and recorded random seed for one deterministic run."""

    duration_s: float = 1.0
    control_period_s: float = 0.005
    seed: int = 0
    visualization_period_s: float = 0.02
    maximum_modeled_motor_current_a: float = 1.0

    def validate(self):
        """Require integer rate ratios so no scheduler rounding policy is hidden."""
        if self.duration_s <= 0.0 or self.control_period_s <= 0.0:
            raise ValueError("duration and control period must be positive")
        if self.maximum_modeled_motor_current_a <= 0.0:
            raise ValueError("modeled motor-current threshold must be positive")
        ratio = self.duration_s / self.control_period_s
        if abs(ratio - round(ratio)) > 1e-12:
            raise ValueError("duration must be an integer number of control periods")
        if self.seed < 0:
            raise ValueError("seed must be nonnegative")
        visualization_ratio = self.visualization_period_s / self.control_period_s
        if (
            visualization_ratio < 1.0
            or abs(visualization_ratio - round(visualization_ratio)) > 1e-12
        ):
            raise ValueError(
                "visualization period must be an integer number of control periods"
            )


@dataclasses.dataclass(frozen=True)
class TickRecord:
    """Canonical snapshot taken after apply and before interval integration.

    Raw sample, estimate, plant truth, energy, and actions therefore describe
    the same release instant. The next record observes the state produced by
    integrating the prior record's applied action for one control period.
    """

    tick: int
    release_time_ns: int
    raw_sample: object
    estimated_state: object
    requested_action: Action
    applied_action: Action
    true_state: object
    motor_voltage_v: float
    motor_current_a: float
    motor_current_limit_exceeded: bool
    motor_torque_n_m: float
    energy_j: float


@dataclasses.dataclass(frozen=True)
class SimulationResult:
    """Immutable control-rate records plus lower-rate visualization indices."""

    config: SimulationConfig
    controller_id: str
    records: tuple
    visualization_ticks: tuple


def run_simulation(backend, controller=None, estimator=None, config=None):
    """Run ``acquire -> estimate -> control -> apply -> record -> integrate``.

    Reset occurs before tick zero. Controller output is zero-order held during
    the following integration interval. Altering this order changes closed-loop
    delay semantics and requires an explicit architecture and replay decision.
    """
    selected_config = config or SimulationConfig()
    selected_config.validate()
    selected_controller = controller or DisabledController()
    selected_estimator = estimator or QuantizedStateEstimator(
        backend.sensors.parameters
    )
    selected_controller.reset()
    selected_estimator.reset()
    tick_count = round(selected_config.duration_s / selected_config.control_period_s)
    records = []
    for tick in range(tick_count):
        sample = backend.acquire()
        state = selected_estimator.update(sample, selected_config.control_period_s)
        requested = selected_controller.step(state, selected_config.control_period_s)
        # Phase 2 has no separate limiter yet; preserve both fields now so later
        # safety intervention does not require a log-schema redesign.
        backend.apply(requested)
        applied = backend.action
        # Model-based estimators predict the next sample using the action that
        # was actually latched, never the controller's pre-limiter request.
        # Simple sensor-only estimators deliberately need no actuator hook.
        observe_action = getattr(selected_estimator, "observe_applied_action", None)
        if observe_action is not None:
            observe_action(applied)
        records.append(
            TickRecord(
                tick=tick,
                release_time_ns=backend.time_ns,
                raw_sample=sample,
                estimated_state=state,
                requested_action=requested,
                applied_action=applied,
                true_state=backend.plant.state,
                motor_voltage_v=backend.last_motor_result.armature_voltage_v,
                motor_current_a=backend.last_motor_result.current_a,
                # This is monitor-only in Phase 2: it exposes unsafe simulated
                # conditions without pretending the TB6612FNG regulates current.
                motor_current_limit_exceeded=abs(backend.last_motor_result.current_a)
                > selected_config.maximum_modeled_motor_current_a,
                motor_torque_n_m=backend.last_motor_result.arm_torque_n_m,
                energy_j=backend.plant.energy_j(),
            )
        )
        # Integration happens last, making the action from tick k affect the
        # observation at tick k+1 rather than retroactively affecting tick k.
        backend.advance(selected_config.control_period_s)
    return SimulationResult(
        config=selected_config,
        controller_id=selected_controller.controller_id,
        records=tuple(records),
        visualization_ticks=tuple(
            range(
                0,
                tick_count,
                round(
                    selected_config.visualization_period_s
                    / selected_config.control_period_s
                ),
            )
        ),
    )
