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

    # Family data report 3.2 A stall current at 12 V, giving the provisional
    # winding-resistance prior R = V/I = 3.75 ohm. It includes neither supply
    # sag nor bridge resistance and must eventually be measured on this motor.
    resistance_ohm: float = 3.75
    # Family rated output torque/current imply eta*Kt ~= 0.0090 N m/A. We use
    # 0.0104, equal to the back-EMF estimate in SI units for an ideal motor,
    # until gearbox efficiency and motor constants are identified separately.
    torque_constant_n_m_a: float = 0.0104
    # 549 output RPM and a 20:1 gearbox imply about 1150 motor rad/s. Ignoring
    # unknown no-load current gives Ke ~= 12/1150 = 0.0104 V s/rad.
    back_emf_v_s_rad: float = 0.0104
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
