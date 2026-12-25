"""Reduced nonlinear Furuta mechanics in the documented coordinates.

The implementation is the scalar-inertia model in architecture section 7.2,
not a general rigid-body solver. Parameters use SI units and the state order is
``[theta, alpha, theta_dot, alpha_dot]``. Alpha is continuous and unwrapped;
zero is vertically downward and pi is upright.
"""

import dataclasses
import math

import numpy as np


@dataclasses.dataclass(frozen=True)
class MechanicalParameters:
    """Measured and provisional SI parameters for the reduced mechanism.

    Arm inertia is about the vertical base axis. Pendulum inertia is transverse
    about its pivot, not its center of mass. Geometry, pendulum mass, COM, and
    inertia defaults use the documented GL-001 manual and local measurements.
    Arm inertia/friction and pendulum damping remain lower-confidence estimates;
    all values remain subject to independent validation before powered control.
    """

    # Bare steel-plate lower-bound estimate; excludes hub, sensor, and drivetrain.
    arm_inertia_kg_m2: float = 0.001072867
    # Complete removable pendulum assembly measured on a scale.
    pendulum_mass_kg: float = 0.154
    # Base-axis to pendulum-axis spacing from the GL-001 dimensioned drawing.
    arm_radius_m: float = 0.156
    # Pivot-to-balance-point distance measured to +/-0.5 mm.
    pendulum_com_m: float = 0.065
    # Pivot-to-end geometry; not substituted for COM distance or pivot inertia.
    pendulum_length_m: float = 0.135
    # Derived from the video's approximately 0.652 s small-angle decay period.
    pendulum_pivot_inertia_kg_m2: float = 0.00106
    # Composite arm friction is still an uncharacterized engineering placeholder.
    arm_viscous_friction_n_m_s: float = 0.002
    # Preliminary hand-held video envelope fit; lower confidence than inertia.
    pendulum_viscous_friction_n_m_s: float = 0.00017
    # Dry pivot friction. Zero preserves pre-characterization model behavior;
    # measured profiles may enable the regularized Coulomb term explicitly.
    pendulum_coulomb_friction_n_m: float = 0.0
    # Velocity scale used to make Coulomb sign reversal numerically continuous.
    pendulum_coulomb_smoothing_rad_s: float = 0.01
    # Standard gravity, not a locally measured value.
    gravity_m_s2: float = 9.80665
    # Handedness of the measured pendulum coordinate relative to the canonical
    # Furuta derivation. This is independent of ADC electrical slope: reflecting
    # alpha leaves down/upright unchanged but reverses motor-pendulum coupling.
    pendulum_coordinate_sign: int = 1

    def validate(self):
        """Reject nonphysical parameters before they reach matrix operations."""
        positive = (
            self.arm_inertia_kg_m2,
            self.pendulum_mass_kg,
            self.arm_radius_m,
            self.pendulum_com_m,
            self.pendulum_length_m,
            self.pendulum_pivot_inertia_kg_m2,
            self.gravity_m_s2,
        )
        if any(value <= 0.0 for value in positive):
            raise ValueError(
                "inertial, geometric, mass, and gravity values must be positive"
            )
        if self.arm_viscous_friction_n_m_s < 0.0:
            raise ValueError("arm friction must be nonnegative")
        if self.pendulum_viscous_friction_n_m_s < 0.0:
            raise ValueError("pendulum friction must be nonnegative")
        if self.pendulum_coulomb_friction_n_m < 0.0:
            raise ValueError("pendulum Coulomb friction must be nonnegative")
        if self.pendulum_coulomb_smoothing_rad_s <= 0.0:
            raise ValueError("Coulomb smoothing velocity must be positive")
        if self.pendulum_coordinate_sign not in (-1, 1):
            raise ValueError("pendulum coordinate sign must be -1 or +1")


@dataclasses.dataclass(frozen=True)
class PlantState:
    """Continuous state in the fixed theta, alpha, theta-dot, alpha-dot order."""

    arm_position_rad: float = 0.0
    pendulum_position_rad: float = 0.0
    arm_velocity_rad_s: float = 0.0
    pendulum_velocity_rad_s: float = 0.0

    def as_array(self):
        """Return the canonical four-state float64 vector used by integration."""
        return np.array(dataclasses.astuple(self), dtype=np.float64)

    @classmethod
    def from_array(cls, values):
        """Construct canonical scalar state from an integration-stage vector."""
        return cls(*(float(value) for value in values))


class ReducedFurutaPlant:
    """Four-state coupled plant using the architecture's reduced equations.

    ``alpha=0`` is vertically downward and ``alpha=pi`` is upright. Positive
    motor torque initially accelerates positive ``theta``.
    """

    def __init__(self, parameters=None, initial_state=None):
        self.parameters = parameters or MechanicalParameters()
        self.parameters.validate()
        self.state = initial_state or PlantState()
        # Reject a parameter set whose mass matrix is singular at any angle.
        if self._minimum_determinant() <= 0.0:
            raise ValueError("mechanical parameters produce a singular mass matrix")

    def _constants(self):
        # These are A, B, C, and D from architecture section 7.2. Keeping the
        # mapping local makes it harder to confuse COM distance with full length.
        p = self.parameters
        a = p.arm_inertia_kg_m2 + p.pendulum_mass_kg * p.arm_radius_m**2
        b = p.pendulum_pivot_inertia_kg_m2
        c = p.pendulum_mass_kg * p.arm_radius_m * p.pendulum_com_m
        d = p.pendulum_mass_kg * p.gravity_m_s2 * p.pendulum_com_m
        return a, b, c, d

    def _minimum_determinant(self):
        a, b, c, _ = self._constants()
        # det is smallest at sin(alpha)=0 for positive parameters.
        return a * b - c**2

    def mass_matrix(self, alpha_rad):
        """Return the symmetric 2x2 generalized inertia matrix in kg m^2."""
        a, b, c, _ = self._constants()
        sign = self.parameters.pendulum_coordinate_sign
        canonical_alpha = sign * alpha_rad
        sine = math.sin(canonical_alpha)
        cosine = math.cos(canonical_alpha)
        return np.array(
            [
                [a + b * sine**2, sign * c * cosine],
                [sign * c * cosine, b],
            ],
            dtype=np.float64,
        )

    def derivative(self, state, motor_torque_n_m=0.0, external_torque=(0.0, 0.0)):
        """Return ``[theta_dot, alpha_dot, theta_ddot, alpha_ddot]``.

        ``external_torque`` is ordered base then pendulum generalized torque.
        The velocity-coupling, gravity, and viscous terms below are the U and V
        right-hand sides documented with the mass matrix in section 7.2.
        """
        p = self.parameters
        _, b, c, d = self._constants()
        _theta, alpha, theta_dot, alpha_dot = state
        sign = p.pendulum_coordinate_sign
        canonical_alpha = sign * alpha
        canonical_alpha_dot = sign * alpha_dot
        sine = math.sin(canonical_alpha)
        sine_double = math.sin(2.0 * canonical_alpha)
        base_rhs = (
            -b * sine_double * theta_dot * canonical_alpha_dot
            + c * sine * canonical_alpha_dot**2
            - p.arm_viscous_friction_n_m_s * theta_dot
            + motor_torque_n_m
            + external_torque[0]
        )
        pendulum_rhs = (
            0.5 * b * sine_double * theta_dot**2
            - d * sine
            - p.pendulum_viscous_friction_n_m_s * canonical_alpha_dot
            + self.pendulum_friction_torque(canonical_alpha_dot)
            + sign * external_torque[1]
        )
        canonical_mass = np.array(
            [
                [self.mass_matrix(alpha)[0, 0], c * math.cos(canonical_alpha)],
                [c * math.cos(canonical_alpha), b],
            ]
        )
        accelerations = np.linalg.solve(
            canonical_mass, np.array([base_rhs, pendulum_rhs])
        )
        return np.array(
            [theta_dot, alpha_dot, accelerations[0], sign * accelerations[1]],
            dtype=np.float64,
        )

    def pendulum_friction_torque(self, velocity_rad_s):
        """Return regularized Coulomb torque opposing pendulum velocity.

        ``tanh`` approaches the measured constant-magnitude loss away from zero
        while avoiding a discontinuous sign function inside fixed-step RK4.
        This captures sliding friction but not exact zero-velocity stiction.
        """
        p = self.parameters
        return -p.pendulum_coulomb_friction_n_m * math.tanh(
            velocity_rad_s / p.pendulum_coulomb_smoothing_rad_s
        )

    def restrained_pendulum_derivative(self, position_rad, velocity_rad_s):
        """Return scalar pendulum rate/acceleration with the arm rigidly fixed.

        This reduction matches the passive characterization fixture and avoids
        pretending the measured restraint behaves like a finite-gain motor.
        """
        p = self.parameters
        gravity_torque = (
            -p.pendulum_mass_kg
            * p.gravity_m_s2
            * p.pendulum_com_m
            * math.sin(position_rad)
        )
        damping_torque = -p.pendulum_viscous_friction_n_m_s * velocity_rad_s
        acceleration = (
            gravity_torque
            + damping_torque
            + self.pendulum_friction_torque(velocity_rad_s)
        ) / p.pendulum_pivot_inertia_kg_m2
        return np.array([velocity_rad_s, acceleration], dtype=np.float64)

    def step_rk4(self, dt_s, torque_function):
        """Advance one deterministic fixed RK4 step.

        Motor torque is reevaluated at every RK4 stage because back-EMF depends
        on the stage's arm velocity. The action itself remains zero-order held
        by the backend across all stages in a controller interval.
        """
        if dt_s <= 0.0:
            raise ValueError("integration step must be positive")
        start = self.state.as_array()

        def derivative(values):
            """Evaluate one RK4 stage with velocity-dependent motor torque."""
            torque = torque_function(float(values[2]))
            return self.derivative(values, torque)

        k1 = derivative(start)
        k2 = derivative(start + 0.5 * dt_s * k1)
        k3 = derivative(start + 0.5 * dt_s * k2)
        k4 = derivative(start + dt_s * k3)
        result = start + dt_s * (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0
        self.state = PlantState.from_array(result)
        return self.state

    def energy_j(self, state=None):
        """Return kinetic plus gravitational energy relative to downward rest.

        This uses the same mass matrix as the equations of motion, making it an
        independent regression oracle for unforced, frictionless integration.
        """
        selected = state or self.state
        velocity = np.array(
            [selected.arm_velocity_rad_s, selected.pendulum_velocity_rad_s]
        )
        kinetic = (
            0.5 * velocity @ self.mass_matrix(selected.pendulum_position_rad) @ velocity
        )
        p = self.parameters
        potential = (
            p.pendulum_mass_kg
            * p.gravity_m_s2
            * p.pendulum_com_m
            * (1.0 - math.cos(selected.pendulum_position_rad))
        )
        return float(kinetic + potential)
