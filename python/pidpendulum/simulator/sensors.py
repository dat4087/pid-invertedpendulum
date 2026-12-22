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

from pidpendulum.contracts import EstimatedState, RawSample, Validity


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
