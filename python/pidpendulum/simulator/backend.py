"""Simulation backend implementing the shared acquire/apply boundary.

The backend is the sole owner of virtual time, plant truth, held actuator state,
and raw sensor generation. The runner may observe plant truth for logging, but
estimators and controllers receive only ``RawSample``/``EstimatedState`` data.
"""

import math

from pidpendulum.contracts import Action, BridgeMode, Capability

from .mechanics import ReducedFurutaPlant
from .motor import QuasiStaticMotor
from .sensors import SensorModel


class SimBackend:
    """Own virtual time, plant integration, sensing, and actuation.

    The lifecycle for every control tick is ``acquire -> apply -> advance``.
    ``apply`` changes the zero-order-held action without advancing time.
    ``advance`` integrates exactly one or more fixed plant steps and is the only
    operation that advances ``time_ns``.
    """

    def __init__(
        self, plant=None, motor=None, sensors=None, integration_step_s=0.00025
    ):
        if integration_step_s <= 0.0:
            raise ValueError("integration step must be positive")
        self.plant = plant or ReducedFurutaPlant()
        self.motor = motor or QuasiStaticMotor()
        self.sensors = sensors or SensorModel()
        self.integration_step_s = float(integration_step_s)
        # Integer nanoseconds avoid accumulating a floating-point control-clock
        # error. Continuous dynamics still use double-precision seconds.
        self.time_ns = 0
        self.sequence = 0
        self.action = Action()
        self.last_motor_result = self.motor.evaluate(self.action, 0.0)

    @property
    def capabilities(self):
        """Report modeled facilities used by experiment admission checks."""
        return (
            Capability.MOTOR
            | Capability.ARM_ENCODER
            | Capability.PENDULUM_ADC
            | Capability.BATTERY_VOLTAGE
            | Capability.MOTOR_CURRENT
            | Capability.WATCHDOG
        )

    def acquire(self):
        """Sample current truth without integrating or changing the held action."""
        self.sequence += 1
        return self.sensors.sample(
            self.plant.state,
            self.sequence,
            self.time_ns,
            self.motor.parameters.bus_voltage_v,
        )

    def apply(self, action):
        """Validate and latch one action until the next call to ``apply``."""
        # Encoding performs the shared schema, finite-duty, and range checks.
        action.to_wire()
        if action.bridge_mode != BridgeMode.DRIVE and action.duty != 0.0:
            raise ValueError("non-DRIVE actions must request zero duty")
        self.action = action
        self.last_motor_result = self.motor.evaluate(
            action, self.plant.state.arm_velocity_rad_s
        )

    def advance(self, duration_s):
        """Integrate a positive exact multiple of the fixed plant step.

        Rejecting fractional final steps makes the operation count and floating
        point evaluation order identical for identical configurations.
        """
        ratio = duration_s / self.integration_step_s
        steps = round(ratio)
        if steps <= 0 or not math.isclose(ratio, steps, abs_tol=1e-12):
            raise ValueError("duration must be a positive multiple of integration step")
        step_ns = round(self.integration_step_s * 1_000_000_000)
        for _ in range(steps):

            def torque(arm_velocity):
                """Evaluate held action at an RK4 stage's instantaneous speed."""
                # The action is held, but back-EMF makes torque depend on each
                # intermediate RK4 arm velocity.
                result = self.motor.evaluate(self.action, arm_velocity)
                return result.arm_torque_n_m

            self.plant.step_rk4(self.integration_step_s, torque)
            self.time_ns += step_ns
        self.last_motor_result = self.motor.evaluate(
            self.action, self.plant.state.arm_velocity_rad_s
        )
