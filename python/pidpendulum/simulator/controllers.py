"""Safe diagnostic controllers used to verify the simulator pipeline.

The disabled and bounded-drive controllers exercise the pipeline without being
pendulum algorithms. ``EnergySwingUpController`` is a simulation-only first
swing-up slice; no balance controller or automatic capture handoff exists.
"""

import dataclasses
import math

import numpy as np

from pidpendulum.contracts import Action, BridgeMode, Validity


class DisabledController:
    """Always request the value-initialized STANDBY action."""

    controller_id = "disabled-v1"

    def reset(self):
        """Satisfy the common lifecycle; this controller has no history."""

    def step(self, state, dt_s):
        """Ignore observation and time because output is unconditionally safe."""
        del state, dt_s
        return Action()


@dataclasses.dataclass
class BoundedDriveController:
    """Apply constant DRIVE for a bounded number of control ticks.

    The native runtime will eventually enforce experiment duration separately;
    this controller-level bound ensures a simulation command cannot continue
    indefinitely because of runner duration. After ``active_ticks`` it returns
    STANDBY, not zero-duty DRIVE.
    """

    duty: float = 0.05
    active_ticks: int = 20
    controller_id: str = "bounded-drive-v1"

    def __post_init__(self):
        if not -1.0 <= self.duty <= 1.0:
            raise ValueError("duty must be in [-1, 1]")
        if self.active_ticks < 0:
            raise ValueError("active_ticks must be nonnegative")
        self.reset()

    def reset(self):
        """Restart the bounded pulse deterministically at tick zero."""
        self._ticks = 0

    def step(self, state, dt_s):
        """Return the next held action; plant state is deliberately unused."""
        del state
        if dt_s <= 0.0:
            raise ValueError("controller interval must be positive")
        active = self._ticks < self.active_ticks
        self._ticks += 1
        if not active:
            return Action()
        return Action(bridge_mode=BridgeMode.DRIVE, duty=self.duty)


@dataclasses.dataclass
class EnergySwingUpController:
    """Simulation-only energy shaper with centering and latched boundaries.

    Pendulum energy uses ``alpha=0`` downward and ``alpha=pi`` upright. The
    pumping term switches torque with ``alpha_dot*cos(alpha)`` so work is added
    over an oscillation, while arm proportional/derivative feedback discourages
    unbounded base rotation. Duty magnitude and per-tick change are limited.

    This controller does not balance. Entering the configured upright angle and
    rate window latches ``capture_ready`` and requests STANDBY. Exceeding arm
    speed latches ``aborted`` and also requests STANDBY. Absolute arm position
    is deliberately not a safety or capture condition because the installed
    mechanism permits unlimited rotation. Reset is the only way to clear either
    latch, preventing boundary chatter or automatic retry.
    """

    pendulum_mass_kg: float = 0.154
    pendulum_com_m: float = 0.065
    pendulum_inertia_kg_m2: float = 0.00106
    gravity_m_s2: float = 9.80665
    energy_gain: float = 1.0
    arm_position_gain: float = 0.04
    arm_velocity_gain: float = 0.01
    maximum_duty: float = 0.25
    maximum_duty_rate_per_s: float = 2.0
    startup_duty: float = 0.04
    startup_rate_threshold_rad_s: float = 0.05
    capture_angle_rad: float = math.radians(15.0)
    capture_rate_rad_s: float = 3.0
    maximum_arm_velocity_rad_s: float = 15.0
    controller_id: str = "energy-swing-up-sim-v1"

    def __post_init__(self):
        """Validate physical, authority, slew, capture, and abort parameters."""
        positive = (
            self.pendulum_mass_kg,
            self.pendulum_com_m,
            self.pendulum_inertia_kg_m2,
            self.gravity_m_s2,
            self.energy_gain,
            self.maximum_duty,
            self.maximum_duty_rate_per_s,
            self.capture_angle_rad,
            self.capture_rate_rad_s,
            self.maximum_arm_velocity_rad_s,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in positive):
            raise ValueError("swing-up physical and limit parameters must be positive")
        if self.maximum_duty > 1.0:
            raise ValueError("maximum duty must not exceed one")
        if not 0.0 <= self.startup_duty <= self.maximum_duty:
            raise ValueError("startup duty must be within the authority limit")
        if self.startup_rate_threshold_rad_s < 0.0:
            raise ValueError("startup rate threshold must be nonnegative")
        if self.arm_position_gain < 0.0 or self.arm_velocity_gain < 0.0:
            raise ValueError("arm-centering gains must be nonnegative")
        self.reset()

    @property
    def target_energy_j(self):
        """Return gravitational energy required to move down-to-up in joules."""
        return 2.0 * self.pendulum_mass_kg * self.gravity_m_s2 * self.pendulum_com_m

    def pendulum_energy_j(self, state):
        """Estimate pendulum-only kinetic plus downward-relative potential energy."""
        kinetic = 0.5 * self.pendulum_inertia_kg_m2 * state.pendulum_velocity_rad_s**2
        potential = (
            self.pendulum_mass_kg
            * self.gravity_m_s2
            * self.pendulum_com_m
            * (1.0 - math.cos(state.pendulum_position_rad))
        )
        return kinetic + potential

    def reset(self):
        """Clear duty history and both terminal latches for a new simulation."""
        self._previous_duty = 0.0
        self.capture_ready = False
        self.aborted = False

    @staticmethod
    def _upright_error(angle_rad):
        """Return shortest signed pendulum displacement from upright in radians."""
        return math.atan2(math.sin(angle_rad - math.pi), math.cos(angle_rad - math.pi))

    def step(self, state, dt_s):
        """Return bounded energy-shaping duty or latched safe STANDBY output."""
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("controller interval must be finite and positive")
        values = (
            state.arm_position_rad,
            state.pendulum_position_rad,
            state.arm_velocity_rad_s,
            state.pendulum_velocity_rad_s,
        )
        if any(not math.isfinite(value) for value in values):
            self.aborted = True
        required_positions = Validity.ARM_POSITION | Validity.PENDULUM_POSITION
        if state.validity & required_positions != required_positions:
            self.aborted = True
        if abs(state.arm_velocity_rad_s) >= self.maximum_arm_velocity_rad_s:
            self.aborted = True
        upright_error = self._upright_error(state.pendulum_position_rad)
        if (
            abs(upright_error) <= self.capture_angle_rad
            and abs(state.pendulum_velocity_rad_s) <= self.capture_rate_rad_s
        ):
            self.capture_ready = True
        if self.aborted or self.capture_ready:
            self._previous_duty = 0.0
            return Action()

        energy_error_fraction = max(
            0.0,
            (self.target_energy_j - self.pendulum_energy_j(state))
            / self.target_energy_j,
        )
        phase_rate = state.pendulum_velocity_rad_s * math.cos(
            state.pendulum_position_rad
        )
        if abs(phase_rate) < self.startup_rate_threshold_rad_s:
            pump_duty = self.startup_duty
        else:
            # With the documented Furuta signs, base torque opposite to
            # alpha_dot*cos(alpha) increases pendulum energy on average.
            pump_duty = -math.copysign(
                self.energy_gain * energy_error_fraction, phase_rate
            )
        requested = (
            pump_duty
            - self.arm_position_gain * state.arm_position_rad
            - self.arm_velocity_gain * state.arm_velocity_rad_s
        )
        requested = max(-self.maximum_duty, min(self.maximum_duty, requested))
        maximum_change = self.maximum_duty_rate_per_s * dt_s
        duty = max(
            self._previous_duty - maximum_change,
            min(self._previous_duty + maximum_change, requested),
        )
        self._previous_duty = duty
        return Action(bridge_mode=BridgeMode.DRIVE, duty=duty)


@dataclasses.dataclass
class LqrBalanceController:
    """Local upright voltage-feedback controller with bounded duty authority.

    ``gain_voltage`` multiplies arm error, shortest upright error, arm rate, and
    pendulum rate to request average motor voltage. The arm reference is latched
    from the first valid state after reset because unlimited rotation makes the
    capture orientation arbitrary. Missing position validity, leaving the local
    angle/rate region, or invalid bus/limit settings latches safe STANDBY.

    The first sample normally lacks finite-difference velocity validity; it
    requests STANDBY without latching a fault so one valid history interval can
    form. Reset is required after any later terminal abort.
    """

    gain_voltage: tuple
    bus_voltage_v: float = 7.4
    maximum_duty: float = 0.25
    maximum_duty_rate_per_s: float = 5.0
    exit_upright_error_rad: float = math.radians(25.0)
    maximum_arm_velocity_rad_s: float = 15.0
    maximum_pendulum_velocity_rad_s: float = 15.0
    controller_id: str = "lqr-balance-sim-v1"

    def __post_init__(self):
        """Validate gain shape, electrical authority, slew, and local boundaries."""
        if len(self.gain_voltage) != 4 or any(
            not math.isfinite(value) for value in self.gain_voltage
        ):
            raise ValueError("balance gain must contain four finite values")
        positive = (
            self.bus_voltage_v,
            self.maximum_duty,
            self.maximum_duty_rate_per_s,
            self.exit_upright_error_rad,
            self.maximum_arm_velocity_rad_s,
            self.maximum_pendulum_velocity_rad_s,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in positive):
            raise ValueError("balance authority and boundaries must be positive")
        if self.maximum_duty > 1.0 or self.exit_upright_error_rad >= math.pi:
            raise ValueError("balance duty/angle boundaries exceed contract range")
        self.reset()

    @staticmethod
    def _wrapped_error(value, reference):
        """Return shortest signed angular displacement from a reference."""
        return math.atan2(math.sin(value - reference), math.cos(value - reference))

    def reset(self):
        """Clear the capture-relative arm reference, duty history, and abort latch."""
        self._arm_reference_rad = None
        self._previous_duty = 0.0
        self.aborted = False
        self.requested_voltage_v = 0.0

    def step(self, state, dt_s):
        """Apply saturated discrete LQR feedback or request safe STANDBY."""
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("controller interval must be finite and positive")
        required_positions = Validity.ARM_POSITION | Validity.PENDULUM_POSITION
        if state.validity & required_positions != required_positions:
            self.aborted = True
        if self.aborted:
            self._previous_duty = 0.0
            return Action()
        if self._arm_reference_rad is None:
            self._arm_reference_rad = state.arm_position_rad
        required_rates = Validity.ARM_VELOCITY | Validity.PENDULUM_VELOCITY
        if state.validity & required_rates != required_rates:
            return Action()
        values = (
            state.arm_position_rad,
            state.pendulum_position_rad,
            state.arm_velocity_rad_s,
            state.pendulum_velocity_rad_s,
        )
        if any(not math.isfinite(value) for value in values):
            self.aborted = True
            return Action()
        upright_error = self._wrapped_error(state.pendulum_position_rad, math.pi)
        if (
            abs(upright_error) >= self.exit_upright_error_rad
            or abs(state.arm_velocity_rad_s) >= self.maximum_arm_velocity_rad_s
            or abs(state.pendulum_velocity_rad_s)
            >= self.maximum_pendulum_velocity_rad_s
        ):
            self.aborted = True
            self._previous_duty = 0.0
            return Action()
        state_error = (
            self._wrapped_error(state.arm_position_rad, self._arm_reference_rad),
            upright_error,
            state.arm_velocity_rad_s,
            state.pendulum_velocity_rad_s,
        )
        self.requested_voltage_v = -sum(
            gain * value
            for gain, value in zip(self.gain_voltage, state_error, strict=True)
        )
        requested_duty = self.requested_voltage_v / self.bus_voltage_v
        requested_duty = max(-self.maximum_duty, min(self.maximum_duty, requested_duty))
        maximum_change = self.maximum_duty_rate_per_s * dt_s
        duty = max(
            self._previous_duty - maximum_change,
            min(self._previous_duty + maximum_change, requested_duty),
        )
        self._previous_duty = duty
        return Action(bridge_mode=BridgeMode.DRIVE, duty=duty)


@dataclasses.dataclass
class ObserverLqrBalanceController:
    """Local LQR using a model-based observer and position measurements only.

    The observer predicts with the prior actually requested, slew-limited motor
    voltage and corrects from arm and pendulum positions. It never consumes the
    finite-difference velocity fields. The arm reference is latched at reset
    entry, and angular innovations use shortest-path errors. Position loss,
    nonfinite input, or leaving the local measured/estimated envelope latches
    STANDBY until reset.
    """

    gain_voltage: tuple
    discrete_a: tuple
    discrete_b_voltage: tuple
    correction_gain: tuple
    sample_period_s: float = 0.005
    bus_voltage_v: float = 7.4
    maximum_duty: float = 0.4
    maximum_duty_rate_per_s: float = 20.0
    exit_upright_error_rad: float = math.radians(25.0)
    maximum_arm_velocity_rad_s: float = 15.0
    maximum_pendulum_velocity_rad_s: float = 15.0
    controller_id: str = "observer-lqr-balance-sim-v1"

    def __post_init__(self):
        """Validate matrix shapes, finite values, authority, and safety bounds."""
        self._a = np.asarray(self.discrete_a, dtype=float)
        self._b = np.asarray(self.discrete_b_voltage, dtype=float).reshape(4)
        self._l = np.asarray(self.correction_gain, dtype=float)
        self._k = np.asarray(self.gain_voltage, dtype=float)
        if (
            self._a.shape != (4, 4)
            or self._l.shape != (4, 2)
            or self._k.shape != (4,)
            or not np.all(np.isfinite(self._a))
            or not np.all(np.isfinite(self._b))
            or not np.all(np.isfinite(self._l))
            or not np.all(np.isfinite(self._k))
        ):
            raise ValueError("observer/LQR matrices must be finite canonical shapes")
        positive = (
            self.sample_period_s,
            self.bus_voltage_v,
            self.maximum_duty,
            self.maximum_duty_rate_per_s,
            self.exit_upright_error_rad,
            self.maximum_arm_velocity_rad_s,
            self.maximum_pendulum_velocity_rad_s,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in positive):
            raise ValueError("observer balance limits must be finite and positive")
        if self.maximum_duty > 1.0 or self.exit_upright_error_rad >= math.pi:
            raise ValueError("observer balance duty/angle exceeds contract range")
        self.reset()

    @staticmethod
    def _wrapped_error(value, reference):
        """Return shortest signed displacement for measurement innovations."""
        return math.atan2(math.sin(value - reference), math.cos(value - reference))

    def reset(self):
        """Clear reference, observer state, prior input, slew, and abort latch."""
        self._arm_reference_rad = None
        self._estimate = None
        self._previous_voltage_v = 0.0
        self._previous_duty = 0.0
        self.requested_voltage_v = 0.0
        self.aborted = False

    @property
    def estimated_state_vector(self):
        """Return an immutable diagnostic copy in canonical error-state order."""
        if self._estimate is None:
            return None
        return tuple(float(value) for value in self._estimate)

    def step(self, state, dt_s):
        """Correct the observer, apply LQR and limits, or latch safe STANDBY."""
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("controller interval must be finite and positive")
        if not math.isclose(dt_s, self.sample_period_s, abs_tol=1e-12):
            raise ValueError("controller interval must match observer design period")
        required = Validity.ARM_POSITION | Validity.PENDULUM_POSITION
        if state.validity & required != required:
            self.aborted = True
        positions = (state.arm_position_rad, state.pendulum_position_rad)
        if any(not math.isfinite(value) for value in positions):
            self.aborted = True
        if self.aborted:
            self._previous_duty = 0.0
            self._previous_voltage_v = 0.0
            return Action()
        if self._arm_reference_rad is None:
            self._arm_reference_rad = state.arm_position_rad
        measurement = np.array(
            [
                self._wrapped_error(state.arm_position_rad, self._arm_reference_rad),
                self._wrapped_error(state.pendulum_position_rad, math.pi),
            ]
        )
        if abs(measurement[1]) >= self.exit_upright_error_rad:
            self.aborted = True
            return Action()
        if self._estimate is None:
            self._estimate = np.array([measurement[0], measurement[1], 0.0, 0.0])
        else:
            predicted = self._a @ self._estimate + self._b * self._previous_voltage_v
            innovation = measurement - predicted[:2]
            innovation[0] = self._wrapped_error(measurement[0], predicted[0])
            innovation[1] = self._wrapped_error(measurement[1], predicted[1])
            self._estimate = predicted + self._l @ innovation
        if (
            abs(self._estimate[2]) >= self.maximum_arm_velocity_rad_s
            or abs(self._estimate[3]) >= self.maximum_pendulum_velocity_rad_s
        ):
            self.aborted = True
            self._previous_duty = 0.0
            self._previous_voltage_v = 0.0
            return Action()
        self.requested_voltage_v = -float(self._k @ self._estimate)
        requested_duty = max(
            -self.maximum_duty,
            min(self.maximum_duty, self.requested_voltage_v / self.bus_voltage_v),
        )
        maximum_change = self.maximum_duty_rate_per_s * dt_s
        duty = max(
            self._previous_duty - maximum_change,
            min(self._previous_duty + maximum_change, requested_duty),
        )
        self._previous_duty = duty
        self._previous_voltage_v = duty * self.bus_voltage_v
        return Action(bridge_mode=BridgeMode.DRIVE, duty=duty)
