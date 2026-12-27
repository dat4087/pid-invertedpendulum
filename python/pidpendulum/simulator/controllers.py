"""Safe diagnostic controllers used to verify the simulator pipeline.

The disabled and bounded-drive controllers exercise the pipeline without being
pendulum algorithms. ``EnergySwingUpController`` is a simulation-only first
swing-up slice; no balance controller or automatic capture handoff exists.
"""

import dataclasses
import math

import numpy as np

from pidpendulum.contracts import Action, BridgeMode, ControllerMode, Validity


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
    maximum_pendulum_velocity_rad_s: float = 27.0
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
            self.maximum_pendulum_velocity_rad_s,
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
        if abs(state.pendulum_velocity_rad_s) >= self.maximum_pendulum_velocity_rad_s:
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
class CaptureAwareSwingUpController(EnergySwingUpController):
    """Signed-energy swing-up with a lower target near upright capture.

    The reduced Furuta model needs more than the pendulum-only potential target
    while far from upright because appreciable energy remains in coupled arm
    motion. ``far_target_energy_scale`` supplies that margin. Inside
    ``energy_transition_angle_rad`` the target returns to the physical upright
    pendulum energy, so signed energy feedback actively removes overshoot rather
    than merely stopping its pump. Capture decisions remain the hybrid mode
    manager's responsibility; this class never latches ``capture_ready``.
    """

    far_target_energy_scale: float = 1.5
    near_target_energy_scale: float = 1.0
    energy_transition_angle_rad: float = math.radians(30.0)
    controller_id: str = "capture-aware-swing-up-sim-v1"

    def __post_init__(self):
        """Validate inherited limits plus positive target-shaping parameters."""
        super().__post_init__()
        values = (
            self.far_target_energy_scale,
            self.near_target_energy_scale,
            self.energy_transition_angle_rad,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in values):
            raise ValueError("capture-aware energy shaping values must be positive")
        if self.energy_transition_angle_rad >= math.pi:
            raise ValueError("energy transition angle must be below pi")

    def step(self, state, dt_s):
        """Return signed energy feedback without making a capture transition."""
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("controller interval must be finite and positive")
        values = (
            state.arm_position_rad,
            state.pendulum_position_rad,
            state.arm_velocity_rad_s,
            state.pendulum_velocity_rad_s,
        )
        required_positions = Validity.ARM_POSITION | Validity.PENDULUM_POSITION
        if (
            any(not math.isfinite(value) for value in values)
            or state.validity & required_positions != required_positions
            or abs(state.arm_velocity_rad_s) >= self.maximum_arm_velocity_rad_s
            or abs(state.pendulum_velocity_rad_s)
            >= self.maximum_pendulum_velocity_rad_s
        ):
            self.aborted = True
        if self.aborted:
            self._previous_duty = 0.0
            return Action()
        upright_error = abs(self._upright_error(state.pendulum_position_rad))
        target_scale = (
            self.near_target_energy_scale
            if upright_error <= self.energy_transition_angle_rad
            else self.far_target_energy_scale
        )
        shaped_target_j = target_scale * self.target_energy_j
        signed_energy_error_fraction = (
            shaped_target_j - self.pendulum_energy_j(state)
        ) / shaped_target_j
        phase_rate = state.pendulum_velocity_rad_s * math.cos(
            state.pendulum_position_rad
        )
        if abs(phase_rate) < self.startup_rate_threshold_rad_s:
            pump_duty = self.startup_duty
        else:
            pump_duty = (
                -self.energy_gain
                * signed_energy_error_fraction
                * math.copysign(1.0, phase_rate)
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
    voltage and corrects from arm and pendulum positions. It seeds qualified
    estimator rates once at handoff, then the observer owns both rates. The arm
    reference is latched at reset entry, and angular innovations use
    shortest-path errors. Position loss,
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
    positive_coulomb_compensation_v: float = 0.0
    negative_coulomb_compensation_v: float = 0.0
    pendulum_measurement_sign: int = 1
    steady_pendulum_rate_gain_ratio: float = 1.0
    rate_gain_hold_s: float = 0.0
    rate_gain_transition_s: float = 0.0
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
        compensation = (
            self.positive_coulomb_compensation_v,
            self.negative_coulomb_compensation_v,
        )
        if any(not math.isfinite(value) or value < 0.0 for value in compensation):
            raise ValueError("observer Coulomb compensation must be nonnegative")
        if max(compensation) >= self.maximum_duty * self.bus_voltage_v:
            raise ValueError("observer Coulomb compensation consumes all authority")
        if self.pendulum_measurement_sign not in (-1, 1):
            raise ValueError("pendulum measurement sign must be -1 or +1")
        schedule = (
            self.steady_pendulum_rate_gain_ratio,
            self.rate_gain_hold_s,
            self.rate_gain_transition_s,
        )
        if any(not math.isfinite(value) or value < 0.0 for value in schedule):
            raise ValueError("observer rate-gain schedule must be finite/nonnegative")
        if self.steady_pendulum_rate_gain_ratio <= 0.0:
            raise ValueError("steady pendulum-rate gain ratio must be positive")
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
        self.feedback_voltage_terms = (0.0, 0.0, 0.0, 0.0)
        self.limited_linear_voltage_v = 0.0
        self.compensation_voltage_v = 0.0
        self._balance_elapsed_s = 0.0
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
                self.pendulum_measurement_sign
                * self._wrapped_error(state.pendulum_position_rad, math.pi),
            ]
        )
        if abs(measurement[1]) >= self.exit_upright_error_rad:
            self.aborted = True
            return Action()
        if self._estimate is None:
            # Capture has already qualified estimator rates. Seed them once so
            # the observer does not interpret a moving handoff as rest; later
            # releases continue to correct from positions only.
            arm_rate_valid = bool(state.validity & Validity.ARM_VELOCITY)
            pendulum_rate_valid = bool(state.validity & Validity.PENDULUM_VELOCITY)
            rates = (state.arm_velocity_rad_s, state.pendulum_velocity_rad_s)
            if (arm_rate_valid and not math.isfinite(rates[0])) or (
                pendulum_rate_valid and not math.isfinite(rates[1])
            ):
                self.aborted = True
                return Action()
            self._estimate = np.array(
                [
                    measurement[0],
                    measurement[1],
                    rates[0] if arm_rate_valid else 0.0,
                    (
                        self.pendulum_measurement_sign * rates[1]
                        if pendulum_rate_valid
                        else 0.0
                    ),
                ]
            )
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
        # Preserve capture braking, then continuously reduce only the
        # pendulum-rate term after the configured settling interval.
        if self._balance_elapsed_s <= self.rate_gain_hold_s:
            rate_gain_ratio = 1.0
        elif self.rate_gain_transition_s == 0.0:
            rate_gain_ratio = self.steady_pendulum_rate_gain_ratio
        else:
            progress = min(
                1.0,
                (self._balance_elapsed_s - self.rate_gain_hold_s)
                / self.rate_gain_transition_s,
            )
            rate_gain_ratio = 1.0 + progress * (
                self.steady_pendulum_rate_gain_ratio - 1.0
            )
        scheduled_gain = self._k.copy()
        scheduled_gain[3] *= rate_gain_ratio
        self.feedback_voltage_terms = tuple(
            float(-gain * value)
            for gain, value in zip(scheduled_gain, self._estimate, strict=True)
        )
        self.requested_voltage_v = sum(self.feedback_voltage_terms)
        self._balance_elapsed_s += dt_s
        linear_voltage_v = max(
            -self.maximum_duty * self.bus_voltage_v,
            min(
                self.maximum_duty * self.bus_voltage_v,
                self.requested_voltage_v,
            ),
        )
        self.limited_linear_voltage_v = linear_voltage_v
        if linear_voltage_v > 0.0:
            physical_voltage_v = linear_voltage_v + self.positive_coulomb_compensation_v
        elif linear_voltage_v < 0.0:
            physical_voltage_v = linear_voltage_v - self.negative_coulomb_compensation_v
        else:
            physical_voltage_v = 0.0
        self.compensation_voltage_v = physical_voltage_v - linear_voltage_v
        requested_duty = max(
            -self.maximum_duty,
            min(self.maximum_duty, physical_voltage_v / self.bus_voltage_v),
        )
        maximum_change = self.maximum_duty_rate_per_s * dt_s
        duty = max(
            self._previous_duty - maximum_change,
            min(self._previous_duty + maximum_change, requested_duty),
        )
        self._previous_duty = duty
        # The observer matrices describe the Coulomb-free local plant. Feed
        # them the equivalent linear voltage remaining after removing the
        # compensation actually delivered through the physical-duty slew.
        delivered_voltage_v = duty * self.bus_voltage_v
        if delivered_voltage_v > self.positive_coulomb_compensation_v:
            self._previous_voltage_v = (
                delivered_voltage_v - self.positive_coulomb_compensation_v
            )
        elif delivered_voltage_v < -self.negative_coulomb_compensation_v:
            self._previous_voltage_v = (
                delivered_voltage_v + self.negative_coulomb_compensation_v
            )
        else:
            self._previous_voltage_v = 0.0
        return Action(bridge_mode=BridgeMode.DRIVE, duty=duty)


@dataclasses.dataclass
class SwingUpBalanceController:
    """Simulation-only hysteretic swing-up, capture, and balance mode manager.

    Capture requires measured/estimated pendulum angle and rate plus arm rate to
    remain inside entry bounds for ``capture_dwell_ticks`` releases. CAPTURE
    requests STANDBY, creating a deliberate zero-command boundary before the
    balance observer latches its arm reference and ramps from zero. Leaving the
    wider capture-exit bounds returns to a reset swing-up controller. Once
    BALANCE starts, any observer/LQR abort enters latched FAULT rather than
    automatically applying another nonlinear swing command.
    """

    swing_up: object
    balance: object
    capture_energy: object = None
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
    controller_id: str = "swing-up-balance-hybrid-sim-v1"

    def __post_init__(self):
        """Validate hysteresis, rates, dwell, and child-controller contracts."""
        entry = (
            self.capture_entry_angle_rad,
            self.capture_entry_pendulum_rate_rad_s,
            self.capture_entry_arm_rate_rad_s,
        )
        exit_values = (
            self.capture_exit_angle_rad,
            self.capture_exit_pendulum_rate_rad_s,
            self.capture_exit_arm_rate_rad_s,
        )
        if any(
            not math.isfinite(value) or value <= 0.0 for value in (*entry, *exit_values)
        ):
            raise ValueError("hybrid capture boundaries must be finite and positive")
        if any(
            exit_value <= entry_value
            for entry_value, exit_value in zip(entry, exit_values, strict=True)
        ):
            raise ValueError("hybrid capture exit bounds must exceed entry bounds")
        if self.capture_exit_angle_rad >= math.pi or self.capture_dwell_ticks < 1:
            raise ValueError("hybrid angle/dwell settings are outside contract range")
        if (
            not math.isfinite(self.capture_minimum_upright_lead_time_s)
            or self.capture_minimum_upright_lead_time_s < 0.0
        ):
            raise ValueError("capture lead time must be finite and nonnegative")
        brake_values = (
            self.capture_brake_entry_angle_rad,
            self.capture_brake_entry_pendulum_rate_rad_s,
            self.capture_brake_entry_arm_rate_rad_s,
            self.capture_brake_exit_angle_rad,
            self.capture_brake_exit_pendulum_rate_rad_s,
            self.capture_brake_exit_arm_rate_rad_s,
            self.capture_brake_gain,
            self.capture_brake_maximum_duty,
            self.capture_brake_maximum_duty_rate_per_s,
            self.capture_brake_minimum_energy_scale,
        )
        if any(not math.isfinite(value) or value < 0.0 for value in brake_values):
            raise ValueError("capture-brake settings must be finite and nonnegative")
        self._capture_brake_enabled = any(value > 0.0 for value in brake_values)
        if self._capture_brake_enabled and (
            any(value <= 0.0 for value in brake_values)
            or self.capture_brake_entry_angle_rad >= self.capture_brake_exit_angle_rad
            or self.capture_brake_entry_pendulum_rate_rad_s
            >= self.capture_brake_exit_pendulum_rate_rad_s
            or self.capture_brake_entry_arm_rate_rad_s
            >= self.capture_brake_exit_arm_rate_rad_s
            or self.capture_brake_exit_angle_rad >= math.pi
            or self.capture_brake_maximum_duty > 1.0
        ):
            raise ValueError("enabled capture-brake settings require strict hysteresis")
        if self.capture_coast_enabled:
            if (
                not self._capture_brake_enabled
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
        if not all(
            hasattr(child, "reset") and hasattr(child, "step")
            for child in (self.swing_up, self.balance)
        ):
            raise TypeError("hybrid child controllers must implement reset and step")
        if self.capture_energy is not None and not (
            hasattr(self.capture_energy, "reset")
            and hasattr(self.capture_energy, "step")
        ):
            raise TypeError("capture-energy controller must implement reset and step")
        self.reset()

    @staticmethod
    def _upright_error(angle_rad):
        """Return the shortest absolute angular distance from upright."""
        return abs(
            math.atan2(math.sin(angle_rad - math.pi), math.cos(angle_rad - math.pi))
        )

    def reset(self):
        """Reset both children and begin a new simulation in SWING_UP."""
        self.swing_up.reset()
        self.balance.reset()
        if self.capture_energy is not None:
            self.capture_energy.reset()
        self.mode = ControllerMode.SWING_UP
        self._capture_ticks = 0
        self._capture_brake_previous_duty = 0.0
        self._capture_coast_elapsed_s = 0.0
        self.first_capture_time_s = None
        self.balance_entry_time_s = None
        self.aborted = False
        # Simulation-only history supports result bundles and animation without
        # changing the shared real-time TickRecord contract.
        self.mode_history = []

    def _emit(self, action):
        """Record the post-transition mode paired with one returned action."""
        self.mode_history.append(self.mode)
        return action

    def _inside(self, state, angle, pendulum_rate, arm_rate):
        """Test one complete capture boundary using position and both rates."""
        return (
            self._upright_error(state.pendulum_position_rad) <= angle
            and abs(state.pendulum_velocity_rad_s) <= pendulum_rate
            and abs(state.arm_velocity_rad_s) <= arm_rate
        )

    def _inside_capture_entry(self, state):
        """Apply the narrow capture box and optional directional lead gate."""
        if not self._inside(
            state,
            self.capture_entry_angle_rad,
            self.capture_entry_pendulum_rate_rad_s,
            self.capture_entry_arm_rate_rad_s,
        ):
            return False
        if self.capture_minimum_upright_lead_time_s == 0.0:
            return True
        upright_error = math.atan2(
            math.sin(state.pendulum_position_rad - math.pi),
            math.cos(state.pendulum_position_rad - math.pi),
        )
        return upright_error * state.pendulum_velocity_rad_s <= 0.0 and abs(
            upright_error
        ) >= self.capture_minimum_upright_lead_time_s * abs(
            state.pendulum_velocity_rad_s
        )

    def _capture_brake_action(self, state, dt_s):
        """Remove upright-crossing energy with bounded duty and duty slew."""
        requested = max(
            -self.capture_brake_maximum_duty,
            min(
                self.capture_brake_maximum_duty,
                self.capture_brake_gain * state.pendulum_velocity_rad_s,
            ),
        )
        maximum_change = self.capture_brake_maximum_duty_rate_per_s * dt_s
        duty = max(
            self._capture_brake_previous_duty - maximum_change,
            min(self._capture_brake_previous_duty + maximum_change, requested),
        )
        self._capture_brake_previous_duty = duty
        return Action(bridge_mode=BridgeMode.DRIVE, duty=duty)

    def step(self, state, dt_s):
        """Advance the hybrid state machine and return only its active intent."""
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("controller interval must be finite and positive")
        required_positions = Validity.ARM_POSITION | Validity.PENDULUM_POSITION
        required_rates = Validity.ARM_VELOCITY | Validity.PENDULUM_VELOCITY
        if state.validity & required_positions != required_positions:
            self.mode = ControllerMode.FAULT
            self.aborted = True
        rates_valid = state.validity & required_rates == required_rates
        if self.mode is ControllerMode.FAULT:
            return self._emit(Action())
        if self.mode is ControllerMode.SWING_UP:
            brake_energy_ready = (
                self.capture_brake_minimum_energy_scale == 0.0
                or self.swing_up.pendulum_energy_j(state)
                >= self.capture_brake_minimum_energy_scale
                * self.swing_up.target_energy_j
            )
            if (
                self._capture_brake_enabled
                and rates_valid
                and brake_energy_ready
                and self._inside(
                    state,
                    self.capture_brake_entry_angle_rad,
                    self.capture_brake_entry_pendulum_rate_rad_s,
                    self.capture_brake_entry_arm_rate_rad_s,
                )
            ):
                self.mode = ControllerMode.CAPTURE
                self._capture_ticks = int(self._inside_capture_entry(state))
                self._capture_brake_previous_duty = 0.0
                self._capture_coast_elapsed_s = 0.0
                if self.capture_energy is not None:
                    self.capture_energy.reset()
                if self.first_capture_time_s is None:
                    self.first_capture_time_s = state.timestamp_ns * 1e-9
                if self.capture_coast_enabled:
                    return self._emit(Action(bridge_mode=BridgeMode.COAST))
                return self._emit(self._capture_brake_action(state, dt_s))
            if rates_valid and self._inside_capture_entry(state):
                self.mode = ControllerMode.CAPTURE
                self._capture_ticks = 1
                if self.first_capture_time_s is None:
                    self.first_capture_time_s = state.timestamp_ns * 1e-9
                return self._emit(Action())
            action = self.swing_up.step(state, dt_s)
            if getattr(self.swing_up, "aborted", False):
                self.mode = ControllerMode.FAULT
                self.aborted = True
                return self._emit(Action())
            return self._emit(action)
        if self.mode is ControllerMode.CAPTURE:
            if not rates_valid:
                self.mode = ControllerMode.FAULT
                self.aborted = True
                return self._emit(Action())
            if self.capture_energy is not None:
                if (
                    abs(state.pendulum_velocity_rad_s)
                    > self.capture_brake_exit_pendulum_rate_rad_s
                    or abs(state.arm_velocity_rad_s)
                    > self.capture_brake_exit_arm_rate_rad_s
                ):
                    self.swing_up.reset()
                    self.mode = ControllerMode.SWING_UP
                    self._capture_ticks = 0
                    return self._emit(self.swing_up.step(state, dt_s))
                if self._inside_capture_entry(state):
                    self._capture_ticks += 1
                else:
                    self._capture_ticks = 0
                if self._capture_ticks < self.capture_dwell_ticks:
                    action = self.capture_energy.step(state, dt_s)
                    if getattr(self.capture_energy, "aborted", False):
                        self.mode = ControllerMode.FAULT
                        self.aborted = True
                        return self._emit(Action())
                    return self._emit(action)
            elif self._capture_brake_enabled:
                if self.capture_coast_enabled:
                    self._capture_coast_elapsed_s += dt_s
                coast_limit_reached = self.capture_coast_enabled and (
                    abs(state.pendulum_velocity_rad_s)
                    > self.capture_coast_maximum_pendulum_rate_rad_s
                    or abs(state.arm_velocity_rad_s)
                    > self.capture_coast_maximum_arm_rate_rad_s
                    or self._capture_coast_elapsed_s >= self.capture_coast_timeout_s
                )
                active_brake_exit = not self.capture_coast_enabled and not self._inside(
                    state,
                    self.capture_brake_exit_angle_rad,
                    self.capture_brake_exit_pendulum_rate_rad_s,
                    self.capture_brake_exit_arm_rate_rad_s,
                )
                if coast_limit_reached or active_brake_exit:
                    self.swing_up.reset()
                    self.mode = ControllerMode.SWING_UP
                    self._capture_ticks = 0
                    self._capture_brake_previous_duty = 0.0
                    self._capture_coast_elapsed_s = 0.0
                    return self._emit(self.swing_up.step(state, dt_s))
                if self._inside_capture_entry(state):
                    self._capture_ticks += 1
                else:
                    self._capture_ticks = 0
                if self._capture_ticks < self.capture_dwell_ticks:
                    if self.capture_coast_enabled:
                        return self._emit(Action(bridge_mode=BridgeMode.COAST))
                    return self._emit(self._capture_brake_action(state, dt_s))
            elif not self._inside(
                state,
                self.capture_exit_angle_rad,
                self.capture_exit_pendulum_rate_rad_s,
                self.capture_exit_arm_rate_rad_s,
            ):
                self.swing_up.reset()
                self.mode = ControllerMode.SWING_UP
                self._capture_ticks = 0
                return self._emit(self.swing_up.step(state, dt_s))
            else:
                self._capture_ticks += 1
                if self._capture_ticks < self.capture_dwell_ticks:
                    return self._emit(Action())
            self.balance.reset()
            self.mode = ControllerMode.BALANCE
            self.balance_entry_time_s = state.timestamp_ns * 1e-9
        action = self.balance.step(state, dt_s)
        if getattr(self.balance, "aborted", False):
            self.mode = ControllerMode.FAULT
            self.aborted = True
            return self._emit(Action())
        return self._emit(action)
