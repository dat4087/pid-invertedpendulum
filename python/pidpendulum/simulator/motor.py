"""Quasi-static DC motor, H-bridge, and fixed supply model.

The reduction ratio is motor-shaft speed divided by arm speed. Positive current
produces positive arm torque. Motor inductance and PWM switching are omitted,
so current reaches its algebraic value within each plant evaluation. This is a
controller-development model, not evidence that hardware current is protected.
"""

import dataclasses
import math

from pidpendulum.contracts import Action, BridgeMode


@dataclasses.dataclass(frozen=True)
class MotorParameters:
    """Provisional motor-side electrical and output-side drive parameters.

    ``torque_constant_n_m_a`` and ``back_emf_v_s_rad`` are motor-shaft
    constants. ``reduction_ratio`` reflects both speed and torque to the arm.
    Resistance values combine the named electrical path only; gearbox loss and
    asymmetric semiconductor drops are not represented in this first model.
    """

    # Repeated installed-motor measurements across commutator positions ranged
    # from 3.7 to 4.2 ohm; 3.95 ohm is their nominal midpoint. Driver and source
    # resistance remain separate model terms.
    resistance_ohm: float = 3.95
    # Five arm-installed, pendulum-removed voltage/current/speed measurements
    # support motor-side Ke ~= 0.0107. Kt uses the equal-SI ideal-motor relation
    # until gearbox efficiency and torque are identified independently.
    torque_constant_n_m_a: float = 0.0107
    back_emf_v_s_rad: float = 0.0107
    reduction_ratio: float = 20.0
    bus_voltage_v: float = 7.4
    driver_resistance_ohm: float = 0.30
    brake_resistance_ohm: float = 0.30

    def validate(self):
        """Reject nonpositive provisional electrical and drivetrain parameters."""
        if min(dataclasses.astuple(self)) <= 0.0:
            raise ValueError("all initial motor parameters must be positive")


@dataclasses.dataclass(frozen=True)
class MotorResult:
    """Electrical and mechanical values produced by one algebraic evaluation."""

    bridge_mode: BridgeMode
    armature_voltage_v: float
    current_a: float
    arm_torque_n_m: float


@dataclasses.dataclass(frozen=True)
class EffectiveDriveParameters:
    """Empirical bridge-aware arm acceleration mapped to generalized torque.

    The identified values have acceleration units because current and effective
    drivetrain inertia were not independently measured. ``reference_inertia``
    maps those accelerations into torque for the verified coupled Furuta
    equations; it does not claim that the bare arm inertia is the complete
    physical drivetrain inertia. Static breakaway remains position-dependent
    and outside this deterministic moving model.
    """

    reference_inertia_kg_m2: float = 0.001072867
    positive_gain_rad_s2_per_v_duty: float = 14.115244
    negative_gain_rad_s2_per_v_duty: float = 15.042724
    drive_decay_per_s: float = 3.6780370
    positive_drive_coulomb_rad_s2: float = 4.2073183
    negative_drive_coulomb_rad_s2: float = 6.8048639
    positive_coast_decay_per_s: float = 0.38133890
    negative_coast_decay_per_s: float = 0.67698399
    positive_coast_coulomb_rad_s2: float = 8.5137948
    negative_coast_coulomb_rad_s2: float = 5.3180771
    positive_brake_decay_per_s: float = 4.7564057
    negative_brake_decay_per_s: float = 4.2100117
    positive_brake_coulomb_rad_s2: float = 6.8435221
    negative_brake_coulomb_rad_s2: float = 5.5397039

    def validate(self):
        """Reject nonfinite, negative, or zero scale assumptions."""
        values = dataclasses.asdict(self)
        if not all(math.isfinite(value) for value in values.values()):
            raise ValueError("effective drive parameters must be finite")
        if self.reference_inertia_kg_m2 <= 0.0:
            raise ValueError("effective drive reference inertia must be positive")
        gains = (
            self.positive_gain_rad_s2_per_v_duty,
            self.negative_gain_rad_s2_per_v_duty,
        )
        if any(value <= 0.0 for value in gains):
            raise ValueError("effective drive gains must be positive")
        excluded = {
            "reference_inertia_kg_m2",
            "positive_gain_rad_s2_per_v_duty",
            "negative_gain_rad_s2_per_v_duty",
        }
        if any(value < 0.0 for name, value in values.items() if name not in excluded):
            raise ValueError("effective drive losses must be nonnegative")


class QuasiStaticMotor:
    """Average-PWM model with behaviorally distinct bridge modes.

    DRIVE uses ``i=(d*Vbus-Ke*N*theta_dot)/(Rm+Rdriver)``. BRAKE shorts the
    terminals through the modeled resistance, so back-EMF produces torque that
    opposes motion. The initial quasi-static COAST and STANDBY cases both have
    zero current and torque after recirculating current decays, but retain
    distinct modes because hardware enable state and later transients differ.
    """

    def __init__(self, parameters=None):
        self.parameters = parameters or MotorParameters()
        self.parameters.validate()

    def evaluate(self, action, arm_velocity_rad_s):
        """Evaluate current and output torque without advancing any hidden state."""
        if not isinstance(action, Action):
            raise TypeError("motor action must use the shared Action contract")
        if not math.isfinite(action.duty) or not -1.0 <= action.duty <= 1.0:
            raise ValueError("duty must be finite and in [-1, 1]")
        p = self.parameters
        # Convert output-arm rate to motor-shaft rate before applying Ke.
        back_emf = p.back_emf_v_s_rad * p.reduction_ratio * arm_velocity_rad_s
        if action.bridge_mode == BridgeMode.DRIVE:
            voltage = action.duty * p.bus_voltage_v
            current = (voltage - back_emf) / (
                p.resistance_ohm + p.driver_resistance_ohm
            )
        elif action.bridge_mode == BridgeMode.BRAKE:
            voltage = 0.0
            current = -back_emf / (p.resistance_ohm + p.brake_resistance_ohm)
        elif action.bridge_mode in (BridgeMode.COAST, BridgeMode.STANDBY):
            return MotorResult(action.bridge_mode, 0.0, 0.0, 0.0)
        else:
            raise ValueError("unsupported bridge mode")
        # Do not clip current here. The TB6612FNG is a voltage-driven bridge,
        # not a current regulator; clipping would change the modeled physics
        # and conceal an unsafe operating point. The runner compares this
        # result with a separately configured diagnostic safety threshold.
        # Ideal reduction multiplies motor torque at the arm. Efficiency and
        # gearbox friction will be added only after characterization data exists.
        torque = p.reduction_ratio * p.torque_constant_n_m_a * current
        return MotorResult(action.bridge_mode, voltage, current, torque)


class CharacterizedMotor:
    """Bridge-aware effective torque model with separate current diagnostics.

    The returned current and voltage come from ``QuasiStaticMotor`` and remain
    provisional electrical diagnostics. Returned torque instead uses the
    identified acceleration-domain model. This deliberate separation avoids
    inventing motor current from evidence that did not measure it.

    At exactly zero speed, DRIVE applies a deterministic static clamp whenever
    its modeled forcing does not exceed moving Coulomb loss. Hardware breakaway
    is position-dependent, so this clamp is only a conservative deterministic
    boundary; the observed intermittent/reliable duty bands remain metadata in
    the v2 characterization profile.
    """

    def __init__(self, effective_parameters=None, electrical_parameters=None):
        self.effective_parameters = effective_parameters or EffectiveDriveParameters()
        self.effective_parameters.validate()
        self._electrical = QuasiStaticMotor(electrical_parameters)
        # SimBackend and sensor construction use this common attribute for the
        # active bus voltage. It intentionally refers to the electrical model.
        self.parameters = self._electrical.parameters

    @staticmethod
    def _direction(value):
        """Return a three-valued sign without a discontinuous signed zero."""
        return 1 if value > 0.0 else (-1 if value < 0.0 else 0)

    def _losses(self, bridge_mode, direction):
        """Select direction- and bridge-specific moving loss coefficients."""
        p = self.effective_parameters
        positive = direction > 0
        if bridge_mode in (BridgeMode.COAST, BridgeMode.STANDBY):
            return (
                p.positive_coast_decay_per_s
                if positive
                else p.negative_coast_decay_per_s,
                p.positive_coast_coulomb_rad_s2
                if positive
                else p.negative_coast_coulomb_rad_s2,
            )
        if bridge_mode == BridgeMode.BRAKE:
            return (
                p.positive_brake_decay_per_s
                if positive
                else p.negative_brake_decay_per_s,
                p.positive_brake_coulomb_rad_s2
                if positive
                else p.negative_brake_coulomb_rad_s2,
            )
        raise ValueError("terminal losses require COAST, STANDBY, or BRAKE")

    def evaluate(self, action, arm_velocity_rad_s):
        """Return electrical diagnostics and characterized generalized torque."""
        electrical = self._electrical.evaluate(action, arm_velocity_rad_s)
        p = self.effective_parameters
        velocity_direction = self._direction(arm_velocity_rad_s)
        if action.bridge_mode == BridgeMode.DRIVE:
            command_direction = self._direction(action.duty)
            motion_direction = velocity_direction or command_direction
            gain = (
                p.positive_gain_rad_s2_per_v_duty
                if action.duty >= 0.0
                else p.negative_gain_rad_s2_per_v_duty
            )
            coulomb = (
                p.positive_drive_coulomb_rad_s2
                if motion_direction >= 0
                else p.negative_drive_coulomb_rad_s2
            )
            forcing = gain * action.duty * self.parameters.bus_voltage_v
            acceleration = (
                forcing
                - p.drive_decay_per_s * arm_velocity_rad_s
                - coulomb * motion_direction
            )
            # A sub-breakaway DRIVE command cannot accelerate opposite its own
            # requested direction merely because the sliding-friction equation
            # was evaluated at rest.
            if velocity_direction == 0 and acceleration * command_direction <= 0.0:
                acceleration = 0.0
        elif velocity_direction:
            decay, coulomb = self._losses(action.bridge_mode, velocity_direction)
            acceleration = -decay * arm_velocity_rad_s - coulomb * velocity_direction
        else:
            acceleration = 0.0
        return dataclasses.replace(
            electrical,
            arm_torque_n_m=p.reference_inertia_kg_m2 * acceleration,
        )


class InductiveDriveMotor:
    """Five-state-analysis motor with continuous DRIVE-mode current.

    This model evaluates the averaged-PWM winding equation
    ``L di/dt = duty*Vbus - (Rm+Rdriver)*i - Ke*N*theta_dot``.  Inductance is
    supplied by each analysis case because it has not been measured on the
    installed motor.  The class intentionally supports DRIVE only: correct
    current recirculation in BRAKE, COAST, and STANDBY requires bridge-topology
    measurements and must not be invented for this operating-envelope study.
    """

    def __init__(self, inductance_h, parameters=None):
        if not math.isfinite(inductance_h) or inductance_h <= 0.0:
            raise ValueError("motor inductance must be finite and positive")
        self.inductance_h = float(inductance_h)
        self.parameters = parameters or MotorParameters()
        self.parameters.validate()

    def current_derivative(self, action, arm_velocity_rad_s, current_a):
        """Return armature-current slope in A/s for an averaged DRIVE command."""
        if not isinstance(action, Action):
            raise TypeError("motor action must use the shared Action contract")
        if action.bridge_mode != BridgeMode.DRIVE:
            raise ValueError("inductive envelope model supports DRIVE mode only")
        if not math.isfinite(action.duty) or not -1.0 <= action.duty <= 1.0:
            raise ValueError("duty must be finite and in [-1, 1]")
        if not math.isfinite(arm_velocity_rad_s) or not math.isfinite(current_a):
            raise ValueError("motor velocity and current must be finite")
        p = self.parameters
        applied_voltage = action.duty * p.bus_voltage_v
        back_emf = p.back_emf_v_s_rad * p.reduction_ratio * arm_velocity_rad_s
        resistance = p.resistance_ohm + p.driver_resistance_ohm
        return (applied_voltage - resistance * current_a - back_emf) / (
            self.inductance_h
        )

    def evaluate(self, action, current_a):
        """Return voltage, continuous current, and torque without advancing state."""
        if action.bridge_mode != BridgeMode.DRIVE:
            raise ValueError("inductive envelope model supports DRIVE mode only")
        p = self.parameters
        return MotorResult(
            bridge_mode=action.bridge_mode,
            armature_voltage_v=action.duty * p.bus_voltage_v,
            current_a=float(current_a),
            arm_torque_n_m=p.reduction_ratio * p.torque_constant_n_m_a * current_a,
        )
