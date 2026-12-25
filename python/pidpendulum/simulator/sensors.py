"""Deterministic encoder, cyclic ADC, and finite-difference estimator models.

The sensor boundary exposes integer counts only. Quantization happens before
estimation, ensuring controllers cannot accidentally consume plant truth.
The pendulum potentiometer rotates continuously but has a configurable invalid
electrical gap. Deterministic count noise and periodic slip-ring dropout allow
repeatable fault studies without pretending their provisional values have been
measured. Encoder rollover remains a later extension. Velocity uses a
configurable first-order low-pass filter driven by monotonic sample timestamps.
"""

import dataclasses
import math

import numpy as np

from pidpendulum.contracts import EstimatedState, RawSample, Validity

from .mechanics import MechanicalParameters, ReducedFurutaPlant
from .motor import (
    CharacterizedMotor,
    EffectiveDriveParameters,
    MotorParameters,
    QuasiStaticMotor,
)


@dataclasses.dataclass(frozen=True)
class SensorParameters:
    """Measured sensor geometry plus configurable deterministic fault behavior.

    ``pendulum_track_start_rad`` is the first valid electrical angle after the
    resistive-track gap. ``pendulum_electrical_span_rad`` maps monotonically
    from ADC zero to full scale; the remainder of one revolution is invalid.
    The defaults reproduce the installed sensor's four-point fit: 3926.5 counts
    at downward, -11.7889 counts/degree in the measured positive direction,
    and a 12.639-degree invalid sector centered 20.613 degrees before downward.
    ``pendulum_sign=-1`` captures the observed decreasing count direction.

    The 1080-count encoder default is the rounded calibration obtained from a
    ten-turn measurement of the installed arm on BeagleBone Blue E1/eQEP0.
    Encoder counts intentionally accumulate without wrapping at this layer.
    Slip-ring noise is a deterministic integer perturbation. A nonzero dropout
    period invalidates the first configured number of samples in each period.
    """

    encoder_counts_per_revolution: int = 1080
    encoder_sign: int = 1
    adc_bits: int = 12
    pendulum_track_start_rad: float = 0.470054508725
    pendulum_electrical_span_rad: float = 6.062592797573
    pendulum_sign: int = -1
    slip_ring_noise_peak_counts: int = 0
    slip_ring_dropout_period_samples: int = 0
    slip_ring_dropout_duration_samples: int = 0
    slip_ring_dropout_start_sample: int = 1
    pendulum_max_propagation_s: float = 0.05
    velocity_filter_cutoff_hz: float = 8.0

    def validate(self):
        """Reject unusable resolutions, track spans, and dropout schedules."""
        if self.encoder_counts_per_revolution <= 0 or self.adc_bits <= 0:
            raise ValueError("sensor resolutions must be positive")
        if self.encoder_sign not in (-1, 1) or self.pendulum_sign not in (-1, 1):
            raise ValueError("sensor signs must be -1 or +1")
        if not 0.0 < self.pendulum_electrical_span_rad < 2.0 * math.pi:
            raise ValueError("pendulum electrical span must be in (0, 2*pi)")
        if self.slip_ring_noise_peak_counts < 0:
            raise ValueError("slip-ring noise magnitude must be nonnegative")
        period = self.slip_ring_dropout_period_samples
        duration = self.slip_ring_dropout_duration_samples
        if period < 0 or duration < 0:
            raise ValueError("slip-ring dropout schedule must be nonnegative")
        if (period == 0 and duration != 0) or (period > 0 and duration >= period):
            raise ValueError("dropout duration must be zero or shorter than period")
        if self.slip_ring_dropout_start_sample < 1:
            raise ValueError("slip-ring dropout start sample must be positive")
        if (
            not math.isfinite(self.pendulum_max_propagation_s)
            or self.pendulum_max_propagation_s < 0.0
        ):
            raise ValueError("pendulum propagation interval must be nonnegative")
        if (
            not math.isfinite(self.velocity_filter_cutoff_hz)
            or self.velocity_filter_cutoff_hz <= 0.0
        ):
            raise ValueError("velocity-filter cutoff must be finite and positive")


class SensorModel:
    """Convert continuous plant state into a versioned ``RawSample``."""

    def __init__(self, parameters=None):
        self.parameters = parameters or SensorParameters()
        self.parameters.validate()

    @property
    def adc_max_count(self):
        """Return the largest unsigned code for the configured ADC width."""
        return (1 << self.parameters.adc_bits) - 1

    def sample(self, state, sequence, timestamp_ns, battery_voltage_v):
        """Quantize one observation and flag gap/dropout samples invalid."""
        p = self.parameters
        encoder = round(
            p.encoder_sign
            * state.arm_position_rad
            * p.encoder_counts_per_revolution
            / (2.0 * math.pi)
        )
        electrical_angle = p.pendulum_sign * state.pendulum_position_rad
        phase = (electrical_angle - p.pendulum_track_start_rad) % (2.0 * math.pi)
        adc_valid = phase <= p.pendulum_electrical_span_rad
        if adc_valid:
            fraction = phase / p.pendulum_electrical_span_rad
            adc = round(fraction * self.adc_max_count)
        else:
            # The installed potentiometer's wiper floats over its track gap and
            # produces apparently arbitrary full-range readings. A stateless
            # hash reproduces that unsafe behavior deterministically without
            # pretending the raw count itself identifies an invalid sample.
            hashed = (sequence * 1_103_515_245 + 12_345) & 0x7FFFFFFF
            adc = hashed % (self.adc_max_count + 1)
        if p.slip_ring_noise_peak_counts:
            # A stateless integer hash makes identical sequence/configuration
            # pairs bitwise reproducible across processes and Python versions.
            span = 2 * p.slip_ring_noise_peak_counts + 1
            hashed = (sequence * 1_103_515_245 + 12_345) & 0x7FFFFFFF
            adc += hashed % span - p.slip_ring_noise_peak_counts
            adc = max(0, min(self.adc_max_count, adc))
        if (
            p.slip_ring_dropout_period_samples
            and sequence >= p.slip_ring_dropout_start_sample
        ):
            offset = (
                sequence - p.slip_ring_dropout_start_sample
            ) % p.slip_ring_dropout_period_samples
            if offset < p.slip_ring_dropout_duration_samples:
                adc_valid = False
        validity = Validity.ARM_ENCODER | Validity.BATTERY_VOLTAGE
        if adc_valid:
            validity |= Validity.PENDULUM_ADC
        return RawSample(
            validity=validity,
            sequence=sequence,
            timestamp_ns=timestamp_ns,
            arm_encoder_count=encoder,
            pendulum_adc_count=adc,
            battery_voltage_v=battery_voltage_v,
        )


class QuantizedStateEstimator:
    """Decode positions and estimate timestamp-aware, filtered velocities.

    The first observation has valid positions but invalid rates because no
    previous sample exists. Each position difference is divided by elapsed
    monotonic sample time, then passed through a one-pole low-pass filter whose
    configured cutoff is in hertz. This suppresses count-to-count velocity
    impulses while making the resulting phase lag explicit and reproducible.

    Across an invalid electrical gap or
    slip-ring dropout, the last measured rate propagates angle for a configured
    bounded interval. On recovery the wrapped measurement is reconciled to the
    nearest predicted revolution and velocity spans the complete measurement
    interval. Longer outages clear pendulum state validity. This requires
    prediction error below pi radians per outage; the eventual safety profile
    must bound that assumption.
    """

    def __init__(self, parameters=None):
        self.parameters = parameters or SensorParameters()
        self.parameters.validate()
        self.reset()

    def reset(self):
        """Discard history so the next observation cannot report a stale rate."""
        self._previous_arm = None
        self._previous_timestamp_ns = None
        self._arm_rate = 0.0
        self._last_valid_pendulum = None
        self._last_valid_pendulum_rate = 0.0
        self._pendulum_elapsed_s = 0.0

    def _filter_rate(self, previous_rate, raw_rate, elapsed_s):
        """Apply an exact-time one-pole update for irregular sample intervals."""
        decay = math.exp(
            -2.0 * math.pi * self.parameters.velocity_filter_cutoff_hz * elapsed_s
        )
        return decay * previous_rate + (1.0 - decay) * raw_rate

    def update(self, sample, dt_s):
        """Produce SI state while propagating input faults and validity."""
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("estimator interval must be finite and positive")
        if self._previous_timestamp_ns is None:
            elapsed_s = dt_s
        else:
            elapsed_s = (sample.timestamp_ns - self._previous_timestamp_ns) * 1e-9
            if not math.isfinite(elapsed_s) or elapsed_s <= 0.0:
                raise ValueError("sample timestamps must increase monotonically")
        self._previous_timestamp_ns = sample.timestamp_ns
        p = self.parameters
        arm = (
            p.encoder_sign
            * sample.arm_encoder_count
            * 2.0
            * math.pi
            / p.encoder_counts_per_revolution
        )
        fraction = sample.pendulum_adc_count / ((1 << p.adc_bits) - 1)
        measured_branch = p.pendulum_sign * (
            p.pendulum_track_start_rad + fraction * p.pendulum_electrical_span_rad
        )
        validity = Validity.NONE
        if sample.validity & Validity.ARM_ENCODER:
            validity |= Validity.ARM_POSITION
        arm_rate = 0.0
        if self._previous_arm is not None:
            raw_arm_rate = (arm - self._previous_arm) / elapsed_s
            self._arm_rate = self._filter_rate(self._arm_rate, raw_arm_rate, elapsed_s)
            arm_rate = self._arm_rate
            if validity & Validity.ARM_POSITION:
                validity |= Validity.ARM_VELOCITY
        self._previous_arm = arm

        pendulum_rate = 0.0
        pendulum = (
            measured_branch
            if self._last_valid_pendulum is None
            else self._last_valid_pendulum
        )
        if self._last_valid_pendulum is not None:
            self._pendulum_elapsed_s += elapsed_s
        if sample.validity & Validity.PENDULUM_ADC:
            validity |= Validity.PENDULUM_POSITION
            if self._last_valid_pendulum is not None:
                predicted = self._last_valid_pendulum + (
                    self._last_valid_pendulum_rate * self._pendulum_elapsed_s
                )
                turns = round((predicted - measured_branch) / (2.0 * math.pi))
                pendulum = measured_branch + turns * 2.0 * math.pi
                raw_pendulum_rate = (
                    pendulum - self._last_valid_pendulum
                ) / self._pendulum_elapsed_s
                pendulum_rate = self._filter_rate(
                    self._last_valid_pendulum_rate,
                    raw_pendulum_rate,
                    self._pendulum_elapsed_s,
                )
                validity |= Validity.PENDULUM_VELOCITY
            else:
                pendulum = measured_branch
            self._last_valid_pendulum = pendulum
            self._last_valid_pendulum_rate = pendulum_rate
            self._pendulum_elapsed_s = 0.0
        elif (
            self._last_valid_pendulum is not None
            and self._pendulum_elapsed_s <= p.pendulum_max_propagation_s
        ):
            pendulum = self._last_valid_pendulum + (
                self._last_valid_pendulum_rate * self._pendulum_elapsed_s
            )
            # A propagated position and its validity must carry the same held
            # rate used for prediction, rather than an unsafe numeric zero.
            pendulum_rate = self._last_valid_pendulum_rate
            validity |= Validity.PENDULUM_POSITION | Validity.PENDULUM_VELOCITY
        return EstimatedState(
            validity=validity,
            faults=sample.faults,
            sequence=sample.sequence,
            timestamp_ns=sample.timestamp_ns,
            arm_position_rad=arm,
            pendulum_position_rad=pendulum,
            arm_velocity_rad_s=arm_rate,
            pendulum_velocity_rad_s=pendulum_rate,
        )


class NonlinearModelStateEstimator:
    """Extended-Kalman-style predictor for the complete Furuta state.

    The estimator predicts with the same nonlinear mechanics and quasi-static
    motor model used by simulation, using the previously *applied* action. Arm
    encoder position corrects every valid release; pendulum ADC position
    corrects only outside the electrical gap. During the gap, model prediction
    continues and pendulum validity is governed by covariance rather than a
    fixed elapsed-time timeout.

    The matching fixed-size C++ implementation is deployable in the native
    runtime and parity-tested against this readable Python reference. Process
    and measurement covariances remain explicit engineering assumptions that
    require refinement from physical characterization data.
    """

    def __init__(
        self,
        sensor_parameters=None,
        plant_parameters=None,
        motor_parameters=None,
        process_covariance_diagonal=(1e-7, 2e-6, 2e-3, 2e-2),
        measurement_covariance_diagonal=(3.4e-5, 2.2e-6),
        maximum_pendulum_position_std_rad=0.35,
        pendulum_innovation_gate_std=6.0,
        minimum_pendulum_innovation_gate_rad=0.15,
        pendulum_innovation_rate_gate_s=0.015,
        maximum_pendulum_innovation_gate_rad=0.40,
        maximum_consecutive_pendulum_rejections=20,
        pendulum_reacquisition_samples=6,
        maximum_pendulum_reacquisition_step_rad=0.15,
        maximum_pendulum_reacquisition_prediction_error_rad=0.5,
        maximum_pendulum_reacquisition_rate_rad_s=15.0,
        pendulum_reacquisition_endpoint_guard_counts=32,
        pendulum_cyclic_approach_counts=128,
        pendulum_cyclic_slow_approach_counts=32,
        pendulum_cyclic_fast_delta_counts=32,
        pendulum_cyclic_endpoint_band_counts=256,
        pendulum_cyclic_reentry_samples=3,
        pendulum_cyclic_reversal_samples=6,
        pendulum_endpoint_reanchor_samples=6,
        pendulum_endpoint_reanchor_excursion_counts=32,
        effective_drive_parameters=None,
    ):
        """Construct the estimator with explicit sensor and plant assumptions.

        Supplying ``effective_drive_parameters`` selects the characterized v2
        torque predictor. In that mode the internal Furuta plant disables its
        separate arm-viscous term because the empirical bridge coefficients
        already contain total detached-arm moving loss. Static breakaway is
        not predicted by either estimator mode.
        """
        self.parameters = sensor_parameters or SensorParameters()
        self.plant_parameters = plant_parameters or MechanicalParameters()
        self.motor_parameters = motor_parameters or MotorParameters()
        self.parameters.validate()
        self.plant_parameters.validate()
        self.motor_parameters.validate()
        self._process_covariance = np.diag(process_covariance_diagonal)
        self._measurement_covariance = np.asarray(
            measurement_covariance_diagonal, dtype=float
        )
        if self._process_covariance.shape != (4, 4) or np.any(
            np.diag(self._process_covariance) <= 0.0
        ):
            raise ValueError("four positive process covariance values are required")
        if self._measurement_covariance.shape != (2,) or np.any(
            self._measurement_covariance <= 0.0
        ):
            raise ValueError("two positive measurement covariance values are required")
        if (
            not math.isfinite(maximum_pendulum_position_std_rad)
            or maximum_pendulum_position_std_rad <= 0.0
        ):
            raise ValueError("pendulum uncertainty limit must be positive")
        self.maximum_pendulum_position_std_rad = maximum_pendulum_position_std_rad
        gates = (
            pendulum_innovation_gate_std,
            minimum_pendulum_innovation_gate_rad,
            maximum_pendulum_innovation_gate_rad,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in gates):
            raise ValueError("pendulum innovation gates must be positive")
        self.pendulum_innovation_gate_std = pendulum_innovation_gate_std
        self.minimum_pendulum_innovation_gate_rad = minimum_pendulum_innovation_gate_rad
        if (
            not math.isfinite(pendulum_innovation_rate_gate_s)
            or pendulum_innovation_rate_gate_s < 0.0
            or maximum_pendulum_innovation_gate_rad
            < minimum_pendulum_innovation_gate_rad
        ):
            raise ValueError("rate-adaptive innovation gate is invalid")
        self.pendulum_innovation_rate_gate_s = pendulum_innovation_rate_gate_s
        self.maximum_pendulum_innovation_gate_rad = maximum_pendulum_innovation_gate_rad
        if maximum_consecutive_pendulum_rejections < 1:
            raise ValueError("consecutive rejection limit must be positive")
        if pendulum_reacquisition_samples < 2:
            raise ValueError("reacquisition requires at least two samples")
        if maximum_pendulum_reacquisition_step_rad <= 0.0:
            raise ValueError("reacquisition step limit must be positive")
        if maximum_pendulum_reacquisition_prediction_error_rad <= 0.0:
            raise ValueError("reacquisition prediction error must be positive")
        if maximum_pendulum_reacquisition_rate_rad_s <= 0.0:
            raise ValueError("reacquisition rate limit must be positive")
        maximum_adc_count = (1 << self.parameters.adc_bits) - 1
        if (
            not 0
            <= pendulum_reacquisition_endpoint_guard_counts
            < (maximum_adc_count // 2)
        ):
            raise ValueError("reacquisition endpoint guard is outside ADC range")
        self.maximum_consecutive_pendulum_rejections = int(
            maximum_consecutive_pendulum_rejections
        )
        self.pendulum_reacquisition_samples = int(pendulum_reacquisition_samples)
        self.maximum_pendulum_reacquisition_step_rad = (
            maximum_pendulum_reacquisition_step_rad
        )
        self.maximum_pendulum_reacquisition_prediction_error_rad = (
            maximum_pendulum_reacquisition_prediction_error_rad
        )
        self.maximum_pendulum_reacquisition_rate_rad_s = (
            maximum_pendulum_reacquisition_rate_rad_s
        )
        self.pendulum_reacquisition_endpoint_guard_counts = int(
            pendulum_reacquisition_endpoint_guard_counts
        )
        if not 0 < pendulum_cyclic_endpoint_band_counts < maximum_adc_count // 2:
            raise ValueError("cyclic endpoint band is outside ADC range")
        if (
            not 0
            < pendulum_cyclic_approach_counts
            <= pendulum_cyclic_endpoint_band_counts
        ):
            raise ValueError("cyclic approach threshold exceeds endpoint band")
        if (
            not 0
            < pendulum_cyclic_slow_approach_counts
            <= pendulum_cyclic_approach_counts
        ):
            raise ValueError("cyclic slow approach threshold exceeds fast threshold")
        if pendulum_cyclic_fast_delta_counts < 2:
            raise ValueError("cyclic fast-motion threshold is too small")
        if pendulum_cyclic_reentry_samples < 2:
            raise ValueError("cyclic reentry requires at least two samples")
        if pendulum_cyclic_reversal_samples < pendulum_cyclic_reentry_samples:
            raise ValueError("cyclic reversal evidence must not be weaker than reentry")
        if not 2 <= pendulum_endpoint_reanchor_samples <= 6:
            raise ValueError("endpoint reanchor samples must be in [2, 6]")
        if not (
            0
            < pendulum_endpoint_reanchor_excursion_counts
            <= pendulum_cyclic_endpoint_band_counts
        ):
            raise ValueError("endpoint reanchor excursion is outside endpoint band")
        self.pendulum_cyclic_endpoint_band_counts = int(
            pendulum_cyclic_endpoint_band_counts
        )
        self.pendulum_cyclic_approach_counts = int(pendulum_cyclic_approach_counts)
        self.pendulum_cyclic_slow_approach_counts = int(
            pendulum_cyclic_slow_approach_counts
        )
        self.pendulum_cyclic_fast_delta_counts = int(pendulum_cyclic_fast_delta_counts)
        self.pendulum_cyclic_reentry_samples = int(pendulum_cyclic_reentry_samples)
        self.pendulum_cyclic_reversal_samples = int(pendulum_cyclic_reversal_samples)
        self.pendulum_endpoint_reanchor_samples = int(
            pendulum_endpoint_reanchor_samples
        )
        self.pendulum_endpoint_reanchor_excursion_counts = int(
            pendulum_endpoint_reanchor_excursion_counts
        )
        if effective_drive_parameters is None:
            prediction_plant = self.plant_parameters
            self._motor = QuasiStaticMotor(self.motor_parameters)
        else:
            if not isinstance(effective_drive_parameters, EffectiveDriveParameters):
                raise TypeError(
                    "effective drive prediction requires EffectiveDriveParameters"
                )
            prediction_plant = dataclasses.replace(
                self.plant_parameters, arm_viscous_friction_n_m_s=0.0
            )
            self._motor = CharacterizedMotor(
                effective_drive_parameters, self.motor_parameters
            )
        self._plant = ReducedFurutaPlant(prediction_plant)
        self.reset()

    def reset(self):
        """Clear state, covariance, timestamp, and prior applied action."""
        from pidpendulum.contracts import Action

        self._state = None
        self._covariance = None
        self._previous_timestamp_ns = None
        self._applied_action = Action()
        self.last_pendulum_measurement_accepted = False
        self.rejected_pendulum_measurement_count = 0
        self.consecutive_pendulum_rejection_count = 0
        self.pendulum_prediction_valid = False
        self.last_pendulum_innovation_rad = 0.0
        self.last_pendulum_innovation_gate_rad = 0.0
        self.completed_pendulum_reacquisition_count = 0
        self._reacquisition_positions = []
        self._reacquisition_elapsed_s = 0.0
        self._endpoint_reanchor_positions = []
        self._endpoint_reanchor_counts = []
        self._endpoint_reanchor_elapsed_s = 0.0
        # The potentiometer has no trustworthy codes while its wiper traverses
        # the electrical gap.  Keep cyclic topology here, ahead of Kalman
        # correction: the mechanical predictor must not be asked to guess which
        # revolution a stable post-gap measurement belongs to.
        self._pendulum_adc_last_count = None
        self._pendulum_adc_direction = 0
        self._pendulum_adc_gap_direction = 0
        self._pendulum_adc_reentry_count = 0
        self._pendulum_adc_central_departure_count = 0
        self._pendulum_adc_central_last_count = None
        self._pendulum_adc_gap_departed_source = False
        self._pendulum_adc_blocked_endpoint = 0
        self._pendulum_adc_block_origin_count = None
        self._pendulum_adc_turns = 0
        self.completed_pendulum_adc_wrap_count = 0
        self.last_pendulum_adc_position_rad = None

    @property
    def covariance(self):
        """Return a diagnostic copy of the current state covariance."""
        if self._covariance is None:
            return None
        return self._covariance.copy()

    @property
    def pendulum_reacquisition_progress(self):
        """Return consistent samples accumulated toward reacquisition."""
        return len(self._reacquisition_positions)

    def observe_applied_action(self, action):
        """Latch the exact action held until the next sensor release."""
        action.to_wire()
        self._applied_action = action

    @staticmethod
    def _wrapped_error(value, reference):
        """Return the shortest angular innovation around ``reference``."""
        return math.atan2(math.sin(value - reference), math.cos(value - reference))

    def _decode_cyclic_pendulum(self, adc_count):
        """Validate one cyclic ADC code and return its continuous angle.

        A validated approach to an endpoint starts a gap crossing.  All codes
        are then ignored until several consecutive samples occupy the opposite
        endpoint band.  This hysteresis rejects the arbitrary intermediate
        values observed on hardware and changes the revolution count exactly
        once per confirmed crossing.
        """
        p = self.parameters
        maximum = (1 << p.adc_bits) - 1
        band = self.pendulum_cyclic_endpoint_band_counts
        low = adc_count <= band
        high = adc_count >= maximum - band

        if self._pendulum_adc_last_count is None:
            # Starting at an endpoint (the normal hanging-down calibration)
            # provides no approach direction.  Block that endpoint until the
            # wiper has demonstrably moved onto the central track.
            self._pendulum_adc_blocked_endpoint = 1 if high else (-1 if low else 0)
            self._pendulum_adc_block_origin_count = adc_count

        if self._pendulum_adc_gap_direction:
            at_destination = high if self._pendulum_adc_gap_direction > 0 else low
            at_source = low if self._pendulum_adc_gap_direction > 0 else high
            if at_source and not self._pendulum_adc_gap_departed_source:
                # Merely reaching a track endpoint is not proof of entering
                # the gap; a physical turnaround remains a valid measurement.
                self._pendulum_adc_last_count = adc_count
                fraction = adc_count / maximum
                branch = p.pendulum_sign * (
                    p.pendulum_track_start_rad
                    + fraction * p.pendulum_electrical_span_rad
                )
                self.last_pendulum_adc_position_rad = (
                    branch + self._pendulum_adc_turns * 2.0 * math.pi
                )
                return self.last_pendulum_adc_position_rad
            if not at_source:
                self._pendulum_adc_gap_departed_source = True
            if (
                not at_source
                and not at_destination
                and self._pendulum_adc_gap_departed_source
            ):
                central_delta = (
                    None
                    if self._pendulum_adc_central_last_count is None
                    else adc_count - self._pendulum_adc_central_last_count
                )
                coherent = (
                    central_delta is not None
                    and 2 <= abs(central_delta) <= 128
                    and central_delta * self._pendulum_adc_gap_direction > 0
                )
                self._pendulum_adc_central_departure_count = (
                    self._pendulum_adc_central_departure_count + 1 if coherent else 1
                )
                self._pendulum_adc_central_last_count = adc_count
                if (
                    self._pendulum_adc_central_departure_count
                    < self.pendulum_cyclic_reversal_samples
                ):
                    self.last_pendulum_adc_position_rad = None
                    return None
                # Sustained central-track motion is not a traversal of the
                # electrical gap. Cancel the false rail candidate without
                # changing the continuous revolution count.
                self._pendulum_adc_gap_direction = 0
                self._pendulum_adc_reentry_count = 0
                self._pendulum_adc_central_departure_count = 0
                self._pendulum_adc_central_last_count = None
                self._pendulum_adc_gap_departed_source = False
                self._pendulum_adc_direction = 0
                self._pendulum_adc_blocked_endpoint = 0
            else:
                self._pendulum_adc_central_departure_count = 0
                self._pendulum_adc_central_last_count = None
            if self._pendulum_adc_gap_direction:
                self._pendulum_adc_reentry_count = (
                    self._pendulum_adc_reentry_count + 1
                    if at_destination
                    or (at_source and self._pendulum_adc_gap_departed_source)
                    else 0
                )
                required_samples = (
                    self.pendulum_cyclic_reversal_samples
                    if at_source
                    else self.pendulum_cyclic_reentry_samples
                )
                if self._pendulum_adc_reentry_count < required_samples:
                    self.last_pendulum_adc_position_rad = None
                    return None
                if at_source:
                    # Motion reversed while the wiper was in the gap. Return
                    # to the same revolution instead of inventing a turn.
                    self._pendulum_adc_gap_direction = 0
                    self._pendulum_adc_reentry_count = 0
                    self._pendulum_adc_central_departure_count = 0
                    self._pendulum_adc_central_last_count = None
                    self._pendulum_adc_gap_departed_source = False
                    self._pendulum_adc_direction = 0
                    self._pendulum_adc_blocked_endpoint = -2 if low else 2
                    self._pendulum_adc_block_origin_count = adc_count
                else:
                    self._pendulum_adc_turns += self._pendulum_adc_gap_direction
                    self.completed_pendulum_adc_wrap_count += 1
                    self._pendulum_adc_gap_direction = 0
                    self._pendulum_adc_reentry_count = 0
                    self._pendulum_adc_central_departure_count = 0
                    self._pendulum_adc_central_last_count = None
                    self._pendulum_adc_gap_departed_source = False
                    self._pendulum_adc_direction = 0
                    self._pendulum_adc_blocked_endpoint = 2 if high else -2
                    self._pendulum_adc_block_origin_count = adc_count
        elif self._pendulum_adc_last_count is not None:
            delta = adc_count - self._pendulum_adc_last_count
            # Establish direction before evaluating startup excursion. At the
            # nominal swing-up rate there may be only one pre-gap sample in the
            # endpoint band, so deferring this update loses the crossing.
            if 2 <= abs(delta) <= 128:
                self._pendulum_adc_direction = 1 if delta > 0 else -1
            approach = (
                self.pendulum_cyclic_approach_counts
                if abs(delta) >= self.pendulum_cyclic_fast_delta_counts
                else self.pendulum_cyclic_slow_approach_counts
            )
            low_approach = adc_count <= approach
            high_approach = adc_count >= maximum - approach
            shallow_high_rearmed = (
                self._pendulum_adc_blocked_endpoint == 2
                and adc_count < maximum - band // 2
            )
            shallow_low_rearmed = (
                self._pendulum_adc_blocked_endpoint == -2 and adc_count > band // 2
            )
            central_high_rearmed = (
                self._pendulum_adc_blocked_endpoint == 1
                and adc_count < maximum - 2 * band
            )
            central_low_rearmed = (
                self._pendulum_adc_blocked_endpoint == -1 and adc_count > 2 * band
            )
            if any(
                (
                    shallow_high_rearmed,
                    shallow_low_rearmed,
                    central_high_rearmed,
                    central_low_rearmed,
                )
            ):
                self._pendulum_adc_blocked_endpoint = 0
            # A capture may start close to a rail.  Permit its first crossing
            # only after directed motion has exceeded measured stationary
            # endpoint noise by a wide margin.
            if self._pendulum_adc_block_origin_count is not None:
                directed_excursion = adc_count - self._pendulum_adc_block_origin_count
                if (
                    self._pendulum_adc_blocked_endpoint > 0
                    and self._pendulum_adc_direction > 0
                    and directed_excursion >= 64
                ) or (
                    self._pendulum_adc_blocked_endpoint < 0
                    and self._pendulum_adc_direction < 0
                    and directed_excursion <= -64
                ):
                    self._pendulum_adc_blocked_endpoint = 0
            # Normal on-track movement is only a few counts per 5 ms sample.
            # A 128-count ceiling prevents a gap artifact from establishing a
            # false direction while still allowing fast physical rotation.
            if (
                low_approach
                and self._pendulum_adc_direction < 0
                and self._pendulum_adc_blocked_endpoint >= 0
            ):
                self._pendulum_adc_gap_direction = 1
                self._pendulum_adc_reentry_count = 0
                self._pendulum_adc_central_departure_count = 0
                self._pendulum_adc_central_last_count = None
                self._pendulum_adc_gap_departed_source = False
                self.last_pendulum_adc_position_rad = None
                return None
            if (
                high_approach
                and self._pendulum_adc_direction > 0
                and self._pendulum_adc_blocked_endpoint <= 0
            ):
                self._pendulum_adc_gap_direction = -1
                self._pendulum_adc_reentry_count = 0
                self._pendulum_adc_central_departure_count = 0
                self._pendulum_adc_central_last_count = None
                self._pendulum_adc_gap_departed_source = False
                self.last_pendulum_adc_position_rad = None
                return None

        self._pendulum_adc_last_count = adc_count
        fraction = adc_count / maximum
        branch = p.pendulum_sign * (
            p.pendulum_track_start_rad + fraction * p.pendulum_electrical_span_rad
        )
        self.last_pendulum_adc_position_rad = (
            branch + self._pendulum_adc_turns * 2.0 * math.pi
        )
        return self.last_pendulum_adc_position_rad

    def _derivative(self, state):
        """Evaluate nonlinear dynamics under the previously applied action."""
        motor = self._motor.evaluate(self._applied_action, float(state[2]))
        return self._plant.derivative(state, motor.arm_torque_n_m)

    def _transition(self, state, elapsed_s):
        """Advance one estimator interval with deterministic RK4 integration."""
        k1 = self._derivative(state)
        k2 = self._derivative(state + 0.5 * elapsed_s * k1)
        k3 = self._derivative(state + 0.5 * elapsed_s * k2)
        k4 = self._derivative(state + elapsed_s * k3)
        return state + elapsed_s * (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0

    def _transition_jacobian(self, state, elapsed_s):
        """Numerically linearize the discrete nonlinear transition at state."""
        perturbations = np.array([1e-6, 1e-6, 1e-5, 1e-5])
        columns = []
        for index, perturbation in enumerate(perturbations):
            delta = np.zeros(4)
            delta[index] = perturbation
            columns.append(
                (
                    self._transition(state + delta, elapsed_s)
                    - self._transition(state - delta, elapsed_s)
                )
                / (2.0 * perturbation)
            )
        return np.column_stack(columns)

    def _correct_scalar(self, index, measurement, variance, angular=False):
        """Apply one scalar Joseph-form covariance and state correction."""
        row = np.zeros(4)
        row[index] = 1.0
        innovation = measurement - self._state[index]
        if angular:
            innovation = self._wrapped_error(measurement, self._state[index])
        innovation_variance = float(row @ self._covariance @ row + variance)
        gain = self._covariance @ row / innovation_variance
        self._state = self._state + gain * innovation
        identity = np.eye(4)
        residual = identity - np.outer(gain, row)
        self._covariance = (
            residual @ self._covariance @ residual.T + np.outer(gain, gain) * variance
        )

    def _reset_endpoint_reanchor(self):
        """Clear the coherent motion-away-from-rail candidate window."""
        self._endpoint_reanchor_positions.clear()
        self._endpoint_reanchor_counts.clear()
        self._endpoint_reanchor_elapsed_s = 0.0

    def _try_endpoint_reanchor(self, sample, branch, elapsed_s):
        """Reanchor state from coherent motion away from one ADC endpoint."""
        maximum = (1 << self.parameters.adc_bits) - 1
        band = self.pendulum_cyclic_endpoint_band_counts
        count = sample.pendulum_adc_count
        if not (count <= band or count >= maximum - band):
            self._reset_endpoint_reanchor()
            return False
        position = self._state[1] + self._wrapped_error(branch, self._state[1])
        if (
            abs(position - self._state[1])
            > self.maximum_pendulum_reacquisition_prediction_error_rad
        ):
            self._reset_endpoint_reanchor()
            return False
        if self._endpoint_reanchor_positions and (
            abs(position - self._endpoint_reanchor_positions[-1])
            > self.maximum_pendulum_reacquisition_step_rad
        ):
            self._reset_endpoint_reanchor()
        if self._endpoint_reanchor_positions:
            self._endpoint_reanchor_elapsed_s += elapsed_s
        self._endpoint_reanchor_positions.append(position)
        self._endpoint_reanchor_counts.append(count)
        if (
            len(self._endpoint_reanchor_positions)
            < self.pendulum_endpoint_reanchor_samples
        ):
            return False
        count_excursion = count - self._endpoint_reanchor_counts[0]
        departed_high = (
            self._endpoint_reanchor_counts[0] >= maximum - band
            and count_excursion <= -self.pendulum_endpoint_reanchor_excursion_counts
        )
        departed_low = (
            self._endpoint_reanchor_counts[0] <= band
            and count_excursion >= self.pendulum_endpoint_reanchor_excursion_counts
        )
        recovered_rate = (
            position - self._endpoint_reanchor_positions[0]
        ) / self._endpoint_reanchor_elapsed_s
        if (not departed_high and not departed_low) or abs(
            recovered_rate
        ) > self.maximum_pendulum_reacquisition_rate_rad_s:
            self._endpoint_reanchor_positions = [position]
            self._endpoint_reanchor_counts = [count]
            self._endpoint_reanchor_elapsed_s = 0.0
            return False
        self._state[1] = position
        self._state[3] = recovered_rate
        for axis in (1, 3):
            self._covariance[axis, :] = 0.0
            self._covariance[:, axis] = 0.0
        self._covariance[1, 1] = self._measurement_covariance[1]
        self._covariance[3, 3] = 1.0
        self.consecutive_pendulum_rejection_count = 0
        self.completed_pendulum_reacquisition_count += 1
        self._reset_endpoint_reanchor()
        return True

    def _try_pendulum_reacquisition(self, sample, branch, elapsed_s):
        """Reinitialize from a short non-rail sequence after prediction expires."""
        guard = self.pendulum_reacquisition_endpoint_guard_counts
        maximum = (1 << self.parameters.adc_bits) - 1
        if not guard < sample.pendulum_adc_count < maximum - guard:
            self._reacquisition_positions.clear()
            self._reacquisition_elapsed_s = 0.0
            return False
        # ``branch`` is already continuous: cyclic topology and revolution
        # count belong to the ADC front end, not model-based reacquisition.
        position = branch
        if (
            not self._reacquisition_positions
            and self.completed_pendulum_adc_wrap_count == 0
            and abs(position - self._state[1])
            > self.maximum_pendulum_reacquisition_prediction_error_rad
        ):
            # Before the first confirmed cyclic crossing, a distant isolated
            # branch still lacks topological evidence and remains ambiguous.
            self._reacquisition_elapsed_s = 0.0
            return False
        # After a confirmed crossing, the decoder has established the physical
        # branch and may safely recover from a large unmodelled disturbance.
        if (
            self._reacquisition_positions
            and abs(position - self._reacquisition_positions[-1])
            > self.maximum_pendulum_reacquisition_step_rad
        ):
            self._reacquisition_positions = [position]
            self._reacquisition_elapsed_s = 0.0
            return False
        if self._reacquisition_positions:
            self._reacquisition_elapsed_s += elapsed_s
        self._reacquisition_positions.append(position)
        if len(self._reacquisition_positions) < self.pendulum_reacquisition_samples:
            return False
        duration = self._reacquisition_elapsed_s
        recovered_rate = (position - self._reacquisition_positions[0]) / duration
        if abs(recovered_rate) > self.maximum_pendulum_reacquisition_rate_rad_s:
            self._reacquisition_positions = [position]
            self._reacquisition_elapsed_s = 0.0
            return False
        self._state[1] = position
        self._state[3] = recovered_rate
        for axis in (1, 3):
            self._covariance[axis, :] = 0.0
            self._covariance[:, axis] = 0.0
        self._covariance[1, 1] = self._measurement_covariance[1]
        self._covariance[3, 3] = 1.0
        self.pendulum_prediction_valid = True
        self.completed_pendulum_reacquisition_count += 1
        self.consecutive_pendulum_rejection_count = 0
        self._reacquisition_positions.clear()
        self._reacquisition_elapsed_s = 0.0
        return True

    def update(self, sample, dt_s):
        """Predict from prior action, correct available positions, and qualify."""
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("estimator interval must be finite and positive")
        if self._previous_timestamp_ns is None:
            elapsed_s = dt_s
        else:
            elapsed_s = (sample.timestamp_ns - self._previous_timestamp_ns) * 1e-9
            if not math.isfinite(elapsed_s) or elapsed_s <= 0.0:
                raise ValueError("sample timestamps must increase monotonically")
        self._previous_timestamp_ns = sample.timestamp_ns
        arm_valid = bool(sample.validity & Validity.ARM_ENCODER)
        pendulum_read = bool(sample.validity & Validity.PENDULUM_ADC)
        p = self.parameters
        arm = (
            p.encoder_sign
            * sample.arm_encoder_count
            * 2.0
            * math.pi
            / p.encoder_counts_per_revolution
        )
        pendulum_branch = (
            self._decode_cyclic_pendulum(sample.pendulum_adc_count)
            if pendulum_read
            else None
        )
        if not pendulum_read and not self._pendulum_adc_gap_direction:
            maximum = (1 << p.adc_bits) - 1
            band = self.pendulum_cyclic_endpoint_band_counts
            if (
                self._pendulum_adc_last_count is not None
                and self._pendulum_adc_last_count <= band
                and self._pendulum_adc_direction < 0
            ):
                self._pendulum_adc_gap_direction = 1
            elif (
                self._pendulum_adc_last_count is not None
                and self._pendulum_adc_last_count >= maximum - band
                and self._pendulum_adc_direction > 0
            ):
                self._pendulum_adc_gap_direction = -1
        if not pendulum_read and self._pendulum_adc_gap_direction:
            # Simulation and future hardware diagnostics may explicitly flag
            # an invalid ADC sample.  Such a flag proves departure from the
            # source endpoint without assigning meaning to the numeric code.
            self._pendulum_adc_gap_departed_source = True
            self._pendulum_adc_reentry_count = 0
        pendulum_measured = pendulum_read and pendulum_branch is not None
        self.last_pendulum_measurement_accepted = False

        if self._state is None:
            if not (arm_valid and pendulum_measured):
                return EstimatedState(
                    validity=Validity.NONE,
                    faults=sample.faults,
                    sequence=sample.sequence,
                    timestamp_ns=sample.timestamp_ns,
                )
            self._state = np.array([arm, pendulum_branch, 0.0, 0.0])
            self._covariance = np.diag([3.4e-5, 2.2e-6, 0.25, 1.0])
            self.last_pendulum_measurement_accepted = True
            self.pendulum_prediction_valid = True
        else:
            transition = self._transition_jacobian(self._state, elapsed_s)
            self._state = self._transition(self._state, elapsed_s)
            self._covariance = (
                transition @ self._covariance @ transition.T + self._process_covariance
            )
            if arm_valid:
                self._correct_scalar(
                    0, arm, self._measurement_covariance[0], angular=False
                )
            if pendulum_measured and self.pendulum_prediction_valid:
                pendulum = pendulum_branch
                # Preserve the continuous predicted branch while comparing an
                # electrically equivalent post-gap measurement modulo 2*pi.
                # A gap reversal may attach the decoder to an adjacent turn;
                # that representation difference is not a physical residual.
                innovation = self._wrapped_error(pendulum, self._state[1])
                innovation_std = math.sqrt(
                    max(
                        0.0,
                        float(self._covariance[1, 1] + self._measurement_covariance[1]),
                    )
                )
                rate_floor = min(
                    self.maximum_pendulum_innovation_gate_rad,
                    self.minimum_pendulum_innovation_gate_rad
                    + self.pendulum_innovation_rate_gate_s * abs(self._state[3]),
                )
                gate = max(
                    rate_floor,
                    self.pendulum_innovation_gate_std * innovation_std,
                )
                self.last_pendulum_innovation_rad = innovation
                self.last_pendulum_innovation_gate_rad = gate
                if abs(innovation) <= gate:
                    self._correct_scalar(
                        1, pendulum, self._measurement_covariance[1], angular=True
                    )
                    self.last_pendulum_measurement_accepted = True
                    self.consecutive_pendulum_rejection_count = 0
                    # An ordinary accepted correction supersedes any earlier
                    # central-track evidence that prediction had diverged.
                    self._reacquisition_positions.clear()
                    self._reacquisition_elapsed_s = 0.0
                    self._reset_endpoint_reanchor()
                else:
                    self.rejected_pendulum_measurement_count += 1
                    maximum = (1 << self.parameters.adc_bits) - 1
                    endpoint = self.pendulum_cyclic_endpoint_band_counts
                    at_endpoint = (
                        sample.pendulum_adc_count <= endpoint
                        or sample.pendulum_adc_count >= maximum - endpoint
                    )
                    # Rail-band disagreement may be the floating wiper rather
                    # than a bad prediction. Ignore it for consecutive-fault
                    # accounting while preserving ordinary central-track
                    # invalidation and accepting plausible endpoint samples.
                    if at_endpoint and self._try_endpoint_reanchor(
                        sample, pendulum, elapsed_s
                    ):
                        self.last_pendulum_measurement_accepted = True
                    elif not at_endpoint:
                        self._reset_endpoint_reanchor()
                        # A model error at a real reversal can produce several
                        # mutually coherent central-track samples which all
                        # disagree with prediction.  Qualify that sequence with
                        # the same bounded step/rate rules used after timeout,
                        # and reanchor before the runtime loses pendulum state.
                        # This does not weaken endpoint/dead-zone rejection.
                        if self._try_pendulum_reacquisition(
                            sample, pendulum, elapsed_s
                        ):
                            self.last_pendulum_measurement_accepted = True
                        else:
                            self.consecutive_pendulum_rejection_count += 1
                            if self.consecutive_pendulum_rejection_count >= (
                                self.maximum_consecutive_pendulum_rejections
                            ):
                                self.pendulum_prediction_valid = False
                                self._reacquisition_positions.clear()
                                self._reacquisition_elapsed_s = 0.0
            elif pendulum_measured:
                self._reset_endpoint_reanchor()
                if self._try_pendulum_reacquisition(sample, pendulum_branch, elapsed_s):
                    self.last_pendulum_measurement_accepted = True
                else:
                    self.rejected_pendulum_measurement_count += 1
                    self.consecutive_pendulum_rejection_count += 1
            else:
                self._reset_endpoint_reanchor()

        validity = Validity.NONE
        if arm_valid:
            validity |= Validity.ARM_POSITION | Validity.ARM_VELOCITY
        pendulum_std = math.sqrt(max(0.0, float(self._covariance[1, 1])))
        if (
            self.pendulum_prediction_valid
            and pendulum_std <= self.maximum_pendulum_position_std_rad
        ):
            validity |= Validity.PENDULUM_POSITION | Validity.PENDULUM_VELOCITY
        return EstimatedState(
            validity=validity,
            faults=sample.faults,
            sequence=sample.sequence,
            timestamp_ns=sample.timestamp_ns,
            arm_position_rad=float(self._state[0]),
            pendulum_position_rad=float(self._state[1]),
            arm_velocity_rad_s=float(self._state[2]),
            pendulum_velocity_rad_s=float(self._state[3]),
        )
