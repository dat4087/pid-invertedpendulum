"""Deterministic encoder, ADC, and finite-difference estimator models.

The sensor boundary exposes integer counts only. Quantization happens before
estimation, ensuring controllers cannot accidentally consume plant truth.
Noise, latency, filtering, rollover, and injected faults remain later model
extensions; their absence is deliberate and recorded by the implementation ID.
"""

import dataclasses
import math

from pidpendulum.contracts import EstimatedState, RawSample, Validity


@dataclasses.dataclass(frozen=True)
class SensorParameters:
    """Resolution, polarity, and calibrated potentiometer branch.

    Encoder counts accumulate without wrapping in this first simulator. The ADC
    represents one non-periodic electrical branch. Angles beyond its endpoints
    clamp to a rail and clear PENDULUM_ADC validity rather than wrapping.
    """

    encoder_counts_per_revolution: int = 1040
    encoder_sign: int = 1
    adc_bits: int = 12
    pendulum_min_rad: float = -0.25
    pendulum_max_rad: float = 2.0 * math.pi + 0.25
    pendulum_sign: int = 1

    def validate(self):
        """Reject unusable resolutions, polarities, and calibration ordering."""
        if self.encoder_counts_per_revolution <= 0 or self.adc_bits <= 0:
            raise ValueError("sensor resolutions must be positive")
        if self.encoder_sign not in (-1, 1) or self.pendulum_sign not in (-1, 1):
            raise ValueError("sensor signs must be -1 or +1")
        if self.pendulum_max_rad <= self.pendulum_min_rad:
            raise ValueError("pendulum calibration range must increase")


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
        """Quantize one observation at an externally supplied virtual time."""
        p = self.parameters
        encoder = round(
            p.encoder_sign
            * state.arm_position_rad
            * p.encoder_counts_per_revolution
            / (2.0 * math.pi)
        )
        electrical_angle = p.pendulum_sign * state.pendulum_position_rad
        fraction = (electrical_angle - p.pendulum_min_rad) / (
            p.pendulum_max_rad - p.pendulum_min_rad
        )
        # Preserve the rail count for diagnostics while validity distinguishes
        # a true endpoint measurement from an out-of-range/disconnected model.
        adc_valid = 0.0 <= fraction <= 1.0
        adc = round(max(0.0, min(1.0, fraction)) * self.adc_max_count)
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
    """Decode calibration and estimate rates by first differences.

    The first observation has valid positions but invalid rates because no
    previous sample exists. This intentionally simple estimator exposes encoder
    and ADC quantization in velocity; filtering belongs in a replaceable later
    estimator rather than being hidden in the simulated sensors.
    """

    def __init__(self, parameters=None):
        self.parameters = parameters or SensorParameters()
        self.parameters.validate()
        self.reset()

    def reset(self):
        """Discard history so the next observation cannot report a stale rate."""
        self._previous = None

    def update(self, sample, dt_s):
        """Produce SI state while propagating input faults and validity."""
        if dt_s <= 0.0:
            raise ValueError("estimator interval must be positive")
        p = self.parameters
        arm = (
            p.encoder_sign
            * sample.arm_encoder_count
            * 2.0
            * math.pi
            / p.encoder_counts_per_revolution
        )
        fraction = sample.pendulum_adc_count / ((1 << p.adc_bits) - 1)
        pendulum = p.pendulum_sign * (
            p.pendulum_min_rad + fraction * (p.pendulum_max_rad - p.pendulum_min_rad)
        )
        validity = Validity.NONE
        if sample.validity & Validity.ARM_ENCODER:
            validity |= Validity.ARM_POSITION
        if sample.validity & Validity.PENDULUM_ADC:
            validity |= Validity.PENDULUM_POSITION
        arm_rate = 0.0
        pendulum_rate = 0.0
        if self._previous is not None:
            arm_rate = (arm - self._previous[0]) / dt_s
            pendulum_rate = (pendulum - self._previous[1]) / dt_s
            if validity & Validity.ARM_POSITION:
                validity |= Validity.ARM_VELOCITY
            if validity & Validity.PENDULUM_POSITION:
                validity |= Validity.PENDULUM_VELOCITY
        self._previous = (arm, pendulum)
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
