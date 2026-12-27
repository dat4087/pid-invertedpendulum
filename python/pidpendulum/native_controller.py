"""Adapters that run deployable C++ controllers inside Python simulation.

This module deliberately contains no control equations. It converts the shared
Python contracts at the host-only pybind11 boundary and returns the same
``Action`` type used by the simulator. The BeagleBone runtime calls these C++
controllers directly and never embeds Python in its real-time process.
"""

import math

from pidpendulum.contracts import (
    Action,
    BridgeMode,
    ControllerMode,
    EstimatedState,
    Fault,
    Validity,
)

_DEFAULT_EXIT_UPRIGHT_ERROR_RAD = math.radians(25.0)
_DEFAULT_ARM_EXCURSION_RAD = math.radians(15.0)
_DEFAULT_ENERGY_TRANSITION_ANGLE_RAD = math.radians(30.0)
_DEFAULT_CAPTURE_ENTRY_ANGLE_RAD = math.radians(15.0)
_DEFAULT_CAPTURE_EXIT_ANGLE_RAD = math.radians(20.0)

try:
    import _pidpendulum_native_controller as _native
except ImportError as error:  # pragma: no cover - exercised outside host builds
    raise ImportError(
        "native controller binding is unavailable; run `pixi run build-host`"
    ) from error


def _step_native(controller, state, dt_s):
    """Convert one Python state to primitives and reconstruct its native action."""
    values = controller.step(
        state.schema_version,
        int(state.validity),
        int(state.faults),
        state.sequence,
        state.timestamp_ns,
        state.arm_position_rad,
        state.pendulum_position_rad,
        state.arm_velocity_rad_s,
        state.pendulum_velocity_rad_s,
        dt_s,
    )
    return Action(values[0], BridgeMode(values[1]), values[2], values[3])


def _flatten_matrix(matrix):
    """Flatten one reviewed nested matrix without importing numeric libraries."""
    return tuple(value for row in matrix for value in row)


class NativeNonlinearStateEstimator:
    """Python adapter for the allocation-free deployable nonlinear estimator."""

    def __init__(self, use_characterized_drive=False):
        """Construct the native estimator with the selected reviewed drive model."""
        self._estimator = _native.NonlinearStateEstimator(use_characterized_drive)

    def reset(self):
        """Clear native state, covariance, prior action, and rejection counts."""
        self._estimator.reset()

    def observe_applied_action(self, action):
        """Provide the exact simulator-latched action for causal prediction."""
        self._estimator.observe_applied_action(
            action.schema_version,
            int(action.bridge_mode),
            action.duty,
            action.diagnostic_led_on,
        )

    def update(self, sample, dt_s):
        """Convert one raw contract sample and return the native SI estimate."""
        values = self._estimator.update(
            sample.schema_version,
            int(sample.validity),
            int(sample.faults),
            sample.sequence,
            sample.timestamp_ns,
            sample.arm_encoder_count,
            sample.pendulum_adc_count,
            sample.battery_voltage_v,
            dt_s,
        )
        return EstimatedState(
            schema_version=values[0],
            validity=Validity(values[1]),
            faults=Fault(values[2]),
            sequence=values[3],
            timestamp_ns=values[4],
            arm_position_rad=values[5],
            pendulum_position_rad=values[6],
            arm_velocity_rad_s=values[7],
            pendulum_velocity_rad_s=values[8],
        )

    @property
    def last_pendulum_measurement_accepted(self):
        """Return whether the latest raw ADC value passed innovation gating."""
        return self._estimator.last_pendulum_measurement_accepted

    @property
    def rejected_pendulum_measurement_count(self):
        """Return rejected raw pendulum corrections since reset."""
        return self._estimator.rejected_pendulum_measurement_count

    @property
    def consecutive_pendulum_rejection_count(self):
        """Return unusable observations since the latest accepted correction."""
        return self._estimator.consecutive_pendulum_rejection_count

    @property
    def pendulum_prediction_valid(self):
        """Return whether prediction remains qualified for controller use."""
        return self._estimator.pendulum_prediction_valid

    @property
    def last_pendulum_innovation_rad(self):
        """Return the latest wrapped pendulum measurement residual."""
        return self._estimator.last_pendulum_innovation_rad

    @property
    def last_pendulum_innovation_gate_rad(self):
        """Return the threshold used for the latest residual decision."""
        return self._estimator.last_pendulum_innovation_gate_rad

    @property
    def pendulum_reacquisition_progress(self):
        """Return consistent samples accumulated toward reacquisition."""
        return self._estimator.pendulum_reacquisition_progress

    @property
    def completed_pendulum_reacquisition_count(self):
        """Return completed pendulum reacquisitions since reset."""
        return self._estimator.completed_pendulum_reacquisition_count

    @property
    def completed_pendulum_adc_wrap_count(self):
        """Return endpoint crossings confirmed by the cyclic ADC front end."""
        return self._estimator.completed_pendulum_adc_wrap_count

    @property
    def state(self):
        """Return the native canonical state for parity diagnostics."""
        return tuple(self._estimator.state)

    @property
    def covariance(self):
        """Return the native row-major covariance for parity diagnostics."""
        return tuple(self._estimator.covariance)


class NativeDisabledController:
    """Python simulator adapter for the native always-STANDBY controller."""

    controller_id = "native-disabled-v1"

    def __init__(self):
        """Construct the allocation-owning host wrapper outside simulation steps."""
        self._controller = _native.DisabledController()

    def reset(self):
        """Reset native controller state before a simulation or replay begins."""
        self._controller.reset()

    def step(self, state, dt_s):
        """Evaluate the native disabled controller for one simulator release."""
        return _step_native(self._controller, state, dt_s)


class NativeManualController:
    """Python simulator adapter for bounded-test native manual intent.

    This controller itself does not clamp duty. Production composition passes
    its request through the native safety supervisor and output limiter before
    backend application. Simulator callers must not mistake it for independent
    motor authorization.
    """

    controller_id = "native-manual-v1"

    def __init__(self, duty=0.0, enabled=False):
        """Create native state and set the initial unclamped manual request."""
        self._controller = _native.ManualController()
        self.set_request(duty, enabled)

    def set_request(self, duty, enabled):
        """Store intent without bypassing downstream native safety or limiting."""
        self._controller.set_request(duty, enabled)

    def reset(self):
        """Erase native enable state and duty so later reuse begins in STANDBY."""
        self._controller.reset()

    def step(self, state, dt_s):
        """Evaluate one native manual-controller release in the simulator."""
        return _step_native(self._controller, state, dt_s)


class NativeArmPositionExcitationController:
    """Simulator adapter for the deployable out-and-back arm position control."""

    controller_id = "native-arm-position-excitation-v1"

    def __init__(
        self,
        sample_period_s=0.005,
        excursion_rad=_DEFAULT_ARM_EXCURSION_RAD,
        outbound_duration_s=0.75,
        return_duration_s=0.75,
        position_gain_duty_per_rad=0.30,
        velocity_gain_duty_per_rad_s=0.05,
        positive_breakaway_duty=0.0,
        negative_breakaway_duty=0.0,
        breakaway_activation_error_rad=0.005817764173314432,
        breakaway_release_motion_rad=0.011635528346628864,
        breakaway_rearm_stationary_s=0.10,
        breakaway_stationary_velocity_rad_s=0.05,
        maximum_duty=0.15,
        maximum_duty_rate_per_s=1.0,
        maximum_position_error_rad=0.35,
        maximum_arm_velocity_rad_s=3.5,
    ):
        """Copy reviewed trajectory, feedback, and authority bounds to C++."""
        self._controller = _native.ArmPositionExcitationController(
            sample_period_s,
            excursion_rad,
            outbound_duration_s,
            return_duration_s,
            position_gain_duty_per_rad,
            velocity_gain_duty_per_rad_s,
            positive_breakaway_duty,
            negative_breakaway_duty,
            breakaway_activation_error_rad,
            breakaway_release_motion_rad,
            breakaway_rearm_stationary_s,
            breakaway_stationary_velocity_rad_s,
            maximum_duty,
            maximum_duty_rate_per_s,
            maximum_position_error_rad,
            maximum_arm_velocity_rad_s,
        )

    @property
    def aborted(self):
        """Return whether invalid input or a tracking limit latched safe output."""
        return self._controller.aborted

    @property
    def phase(self):
        """Return native phase: zero outbound, one return, two hold, three abort."""
        return self._controller.phase

    @property
    def target_position_rad(self):
        """Return the most recently evaluated smooth position reference."""
        return self._controller.target_position_rad

    @property
    def breakaway_active(self):
        """Return whether native control is applying its starting boost."""
        return self._controller.breakaway_active

    def reset(self):
        """Clear captured reference, phase time, prior duty, and abort latch."""
        self._controller.reset()

    def step(self, state, dt_s):
        """Evaluate one native trajectory/position-feedback release."""
        return _step_native(self._controller, state, dt_s)


class NativeObserverLqrBalanceController:
    """Simulator adapter for the deployable native upright observer and LQR.

    Matrices are flattened only at construction on the host binding boundary.
    The native controller then owns fixed-size copies and performs no Python
    calls or allocation in its step path. Public diagnostics support parity
    tests and telemetry; callers must not use them as a second control path.
    """

    controller_id = "native-observer-lqr-balance-v1"

    def __init__(
        self,
        gain_voltage,
        discrete_a,
        discrete_b_voltage,
        correction_gain,
        sample_period_s=0.005,
        bus_voltage_v=7.4,
        maximum_duty=0.4,
        maximum_duty_rate_per_s=20.0,
        exit_upright_error_rad=_DEFAULT_EXIT_UPRIGHT_ERROR_RAD,
        maximum_arm_velocity_rad_s=15.0,
        maximum_pendulum_velocity_rad_s=15.0,
        positive_coulomb_compensation_v=0.0,
        negative_coulomb_compensation_v=0.0,
        pendulum_measurement_sign=1,
    ):
        """Copy one complete versioned SI design into fixed native storage.

        Matrices use the canonical arm error, upright error, arm rate, and
        pendulum rate ordering. Voltage and duty limits have the same units and
        reset/failure semantics as the Python reference controller.
        """
        self._controller = _native.ObserverLqrBalanceController(
            _flatten_matrix(discrete_a),
            _flatten_matrix(discrete_b_voltage),
            _flatten_matrix(correction_gain),
            tuple(gain_voltage),
            sample_period_s,
            bus_voltage_v,
            maximum_duty,
            maximum_duty_rate_per_s,
            exit_upright_error_rad,
            maximum_arm_velocity_rad_s,
            maximum_pendulum_velocity_rad_s,
            positive_coulomb_compensation_v,
            negative_coulomb_compensation_v,
            pendulum_measurement_sign,
        )

    @property
    def aborted(self):
        """Return the native controller's latched local-balance abort state."""
        return self._controller.aborted

    @property
    def requested_voltage_v(self):
        """Return the latest unconstrained native LQR voltage request."""
        return self._controller.requested_voltage_v

    @property
    def estimated_state_vector(self):
        """Return the native observer state or None before initialization."""
        return self._controller.estimated_state

    @property
    def feedback_voltage_terms(self):
        """Return signed native -Kx terms in canonical state order."""
        return self._controller.feedback_voltage_terms

    @property
    def limited_linear_voltage_v(self):
        """Return the native feedback request after local voltage limiting."""
        return self._controller.limited_linear_voltage_v

    @property
    def compensation_voltage_v(self):
        """Return signed moving-friction voltage added after feedback."""
        return self._controller.compensation_voltage_v

    def reset(self):
        """Clear capture reference, observer, prior command, and abort latch."""
        self._controller.reset()

    def step(self, state, dt_s):
        """Evaluate one allocation-free native observer/LQR release."""
        return _step_native(self._controller, state, dt_s)


class NativeCaptureAwareSwingUpController:
    """Simulator adapter for the allocation-free native energy shaper."""

    controller_id = "native-capture-aware-swing-up-v1"

    def __init__(
        self,
        pendulum_mass_kg=0.154,
        pendulum_com_m=0.065,
        pendulum_inertia_kg_m2=0.00106,
        gravity_m_s2=9.80665,
        energy_gain=1.0,
        arm_position_gain=0.04,
        arm_velocity_gain=0.01,
        maximum_duty=0.25,
        maximum_duty_rate_per_s=2.0,
        startup_duty=0.04,
        startup_rate_threshold_rad_s=0.05,
        maximum_arm_velocity_rad_s=15.0,
        maximum_pendulum_velocity_rad_s=27.0,
        far_target_energy_scale=1.5,
        near_target_energy_scale=1.0,
        energy_transition_angle_rad=_DEFAULT_ENERGY_TRANSITION_ANGLE_RAD,
    ):
        """Copy physical, energy-shaping, authority, and speed settings to C++."""
        self._controller = _native.CaptureAwareSwingUpController(
            pendulum_mass_kg,
            pendulum_com_m,
            pendulum_inertia_kg_m2,
            gravity_m_s2,
            energy_gain,
            arm_position_gain,
            arm_velocity_gain,
            maximum_duty,
            maximum_duty_rate_per_s,
            startup_duty,
            startup_rate_threshold_rad_s,
            maximum_arm_velocity_rad_s,
            maximum_pendulum_velocity_rad_s,
            far_target_energy_scale,
            near_target_energy_scale,
            energy_transition_angle_rad,
        )

    @property
    def aborted(self):
        """Return whether native input or speed checks latched terminal output."""
        return self._controller.aborted

    def reset(self):
        """Clear native slew history and the terminal abort latch."""
        self._controller.reset()

    def step(self, state, dt_s):
        """Evaluate one native signed-energy release from an SI estimate."""
        return _step_native(self._controller, state, dt_s)


class NativeSwingUpBalanceController:
    """Adapter for the complete native swing-up/capture/balance controller.

    The adapter records mode history for simulator result bundles, but all
    control equations, transitions, dwell counting, child resets, and terminal
    fault decisions execute in the allocation-free C++ object.
    """

    controller_id = "native-swing-up-balance-hybrid-v1"

    def __init__(
        self,
        swing_settings,
        balance_settings,
        capture_entry_angle_rad=_DEFAULT_CAPTURE_ENTRY_ANGLE_RAD,
        capture_entry_pendulum_rate_rad_s=1.0,
        capture_entry_arm_rate_rad_s=5.0,
        capture_exit_angle_rad=_DEFAULT_CAPTURE_EXIT_ANGLE_RAD,
        capture_exit_pendulum_rate_rad_s=1.5,
        capture_exit_arm_rate_rad_s=7.0,
        capture_dwell_ticks=3,
        capture_minimum_upright_lead_time_s=0.0,
        capture_brake_entry_angle_rad=0.0,
        capture_brake_entry_pendulum_rate_rad_s=0.0,
        capture_brake_entry_arm_rate_rad_s=0.0,
        capture_brake_exit_angle_rad=0.0,
        capture_brake_exit_pendulum_rate_rad_s=0.0,
        capture_brake_exit_arm_rate_rad_s=0.0,
        capture_brake_gain=0.0,
        capture_brake_maximum_duty=0.0,
        capture_brake_maximum_duty_rate_per_s=0.0,
        capture_brake_minimum_energy_scale=0.0,
        capture_coast_enabled=False,
        capture_coast_timeout_s=0.0,
        capture_coast_maximum_pendulum_rate_rad_s=0.0,
        capture_coast_maximum_arm_rate_rad_s=0.0,
    ):
        """Copy both child designs and hybrid hysteresis into native storage."""
        self._controller = _native.SwingUpBalanceController(
            swing_settings["pendulum_mass_kg"],
            swing_settings["pendulum_com_m"],
            swing_settings["pendulum_inertia_kg_m2"],
            swing_settings["gravity_m_s2"],
            swing_settings["energy_gain"],
            swing_settings["arm_position_gain"],
            swing_settings["arm_velocity_gain"],
            swing_settings["maximum_duty"],
            swing_settings["maximum_duty_rate_per_s"],
            swing_settings["startup_duty"],
            swing_settings["startup_rate_threshold_rad_s"],
            swing_settings["maximum_arm_velocity_rad_s"],
            swing_settings["maximum_pendulum_velocity_rad_s"],
            swing_settings["far_target_energy_scale"],
            swing_settings["near_target_energy_scale"],
            swing_settings["energy_transition_angle_rad"],
            _flatten_matrix(balance_settings["discrete_a"]),
            _flatten_matrix(balance_settings["discrete_b_voltage"]),
            _flatten_matrix(balance_settings["correction_gain"]),
            tuple(balance_settings["gain_voltage"]),
            balance_settings.get("sample_period_s", 0.005),
            balance_settings.get("bus_voltage_v", 7.4),
            balance_settings.get("maximum_duty", 0.4),
            balance_settings.get("maximum_duty_rate_per_s", 20.0),
            balance_settings.get(
                "exit_upright_error_rad", _DEFAULT_EXIT_UPRIGHT_ERROR_RAD
            ),
            balance_settings.get("maximum_arm_velocity_rad_s", 15.0),
            balance_settings.get("maximum_pendulum_velocity_rad_s", 15.0),
            balance_settings.get("positive_coulomb_compensation_v", 0.0),
            balance_settings.get("negative_coulomb_compensation_v", 0.0),
            balance_settings.get("pendulum_measurement_sign", 1),
            balance_settings.get("steady_pendulum_rate_gain_ratio", 1.0),
            balance_settings.get("rate_gain_hold_s", 0.0),
            balance_settings.get("rate_gain_transition_s", 0.0),
            capture_entry_angle_rad,
            capture_entry_pendulum_rate_rad_s,
            capture_entry_arm_rate_rad_s,
            capture_exit_angle_rad,
            capture_exit_pendulum_rate_rad_s,
            capture_exit_arm_rate_rad_s,
            capture_dwell_ticks,
            capture_minimum_upright_lead_time_s,
            capture_brake_entry_angle_rad,
            capture_brake_entry_pendulum_rate_rad_s,
            capture_brake_entry_arm_rate_rad_s,
            capture_brake_exit_angle_rad,
            capture_brake_exit_pendulum_rate_rad_s,
            capture_brake_exit_arm_rate_rad_s,
            capture_brake_gain,
            capture_brake_maximum_duty,
            capture_brake_maximum_duty_rate_per_s,
            capture_brake_minimum_energy_scale,
            capture_coast_enabled,
            capture_coast_timeout_s,
            capture_coast_maximum_pendulum_rate_rad_s,
            capture_coast_maximum_arm_rate_rad_s,
        )
        self.mode_history = []

    @classmethod
    def nominal_shadow(cls):
        """Construct the exact immutable profile compiled into the Blue daemon."""
        instance = cls.__new__(cls)
        instance._controller = _native.SwingUpBalanceController.nominal_shadow()
        instance.mode_history = []
        return instance

    @property
    def mode(self):
        """Return the native mode selected after the latest release."""
        return ControllerMode(self._controller.mode)

    @property
    def aborted(self):
        """Return whether native hybrid supervision entered sticky FAULT."""
        return self._controller.aborted

    @property
    def first_capture_time_s(self):
        """Return first native CAPTURE time, or None before capture."""
        timestamp = self._controller.first_capture_timestamp_ns
        return None if timestamp < 0 else timestamp * 1e-9

    @property
    def balance_entry_time_s(self):
        """Return first native BALANCE time, or None before handoff."""
        timestamp = self._controller.balance_entry_timestamp_ns
        return None if timestamp < 0 else timestamp * 1e-9

    def reset(self):
        """Reset both native children, the mode machine, and host diagnostics."""
        self._controller.reset()
        self.mode_history = []

    def step(self, state, dt_s):
        """Evaluate one fully native hybrid release and record its chosen mode."""
        action = _step_native(self._controller, state, dt_s)
        self.mode_history.append(self.mode)
        return action
