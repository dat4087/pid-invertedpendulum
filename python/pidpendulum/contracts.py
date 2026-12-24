"""Python representations of the authoritative native control contracts.

The wire encodings are deliberately explicit and little-endian. They are for
logs, parity fixtures, and future binary telemetry; they never serialize the
compiler-dependent in-memory layout of a C++ structure.

Enum numeric values, field order, and units are schema data and must match
``contracts/native/include/pidpendulum/contracts.hpp``. A numeric zero is not a
measurement unless its corresponding validity bit is set.
"""

import dataclasses
import enum
import struct

CONTRACT_SCHEMA_VERSION = 2


class Validity(enum.IntFlag):
    """Flags distinguishing a valid numeric zero from unavailable data."""

    NONE = 0
    ARM_ENCODER = 1 << 0
    PENDULUM_ADC = 1 << 1
    BATTERY_VOLTAGE = 1 << 2
    ARM_POSITION = 1 << 3
    PENDULUM_POSITION = 1 << 4
    ARM_VELOCITY = 1 << 5
    PENDULUM_VELOCITY = 1 << 6


class Fault(enum.IntFlag):
    """Latched reasons that an observation, state, or output is unsafe."""

    NONE = 0
    SENSOR_INVALID = 1 << 0
    STALE_SAMPLE = 1 << 1
    DEADLINE_MISSED = 1 << 2
    BACKEND_ERROR = 1 << 3
    SUPERVISOR_EXPIRED = 1 << 4
    CAPABILITY_MISSING = 1 << 5
    LIMIT_EXCEEDED = 1 << 6


class BridgeMode(enum.IntEnum):
    """Electrical motor-terminal intent, not merely a telemetry label."""

    STANDBY = 0
    COAST = 1
    BRAKE = 2
    DRIVE = 3


class ControllerMode(enum.IntEnum):
    """High-level native mode-manager state."""

    DISARMED = 0
    CALIBRATE = 1
    CHARACTERIZE = 2
    SWING_UP = 3
    CAPTURE = 4
    BALANCE = 5
    FAULT = 6


class Capability(enum.IntFlag):
    """Backend facilities used to admit or reject an experiment before arming."""

    NONE = 0
    MOTOR = 1 << 0
    ARM_ENCODER = 1 << 1
    PENDULUM_ADC = 1 << 2
    BATTERY_VOLTAGE = 1 << 3
    MOTOR_CURRENT = 1 << 4
    WATCHDOG = 1 << 5
    DIAGNOSTIC_LED = 1 << 6


CAPABILITY_NAMES = {
    "motor": Capability.MOTOR,
    "arm_encoder": Capability.ARM_ENCODER,
    "pendulum_adc": Capability.PENDULUM_ADC,
    "battery_voltage": Capability.BATTERY_VOLTAGE,
    "motor_current": Capability.MOTOR_CURRENT,
    "watchdog": Capability.WATCHDOG,
    "diagnostic_led": Capability.DIAGNOSTIC_LED,
}


def capabilities_from_names(names):
    """Convert configuration spellings to a capability mask."""
    result = Capability.NONE
    for name in names:
        try:
            result |= CAPABILITY_NAMES[name]
        except KeyError as error:
            raise ValueError(f"unknown capability: {name}") from error
    return result


def _check_schema(version):
    if version != CONTRACT_SCHEMA_VERSION:
        raise ValueError(f"unsupported contract schema version: {version}")


@dataclasses.dataclass(frozen=True)
class RawSample:
    """Uncalibrated backend observation.

    ``sequence`` increases per backend acquisition and ``timestamp_ns`` uses
    the backend's monotonic clock. Encoder and ADC values remain raw integer
    counts. ``battery_voltage_v`` is motor-bus voltage in volts. Consumers must
    check each field's validity bit before using its numeric value.
    """

    schema_version: int = CONTRACT_SCHEMA_VERSION
    validity: Validity = Validity.NONE
    faults: Fault = Fault.NONE
    sequence: int = 0
    timestamp_ns: int = 0
    arm_encoder_count: int = 0
    pendulum_adc_count: int = 0
    battery_voltage_v: float = 0.0

    _WIRE = struct.Struct("<HIIQqqHd")

    def to_wire(self):
        """Encode every field explicitly; never expose Python/native padding."""
        _check_schema(self.schema_version)
        return self._WIRE.pack(
            self.schema_version,
            int(self.validity),
            int(self.faults),
            self.sequence,
            self.timestamp_ns,
            self.arm_encoder_count,
            self.pendulum_adc_count,
            self.battery_voltage_v,
        )

    @classmethod
    def from_wire(cls, payload):
        """Decode a complete supported-version raw-sample payload."""
        values = cls._WIRE.unpack(payload)
        _check_schema(values[0])
        return cls(values[0], Validity(values[1]), Fault(values[2]), *values[3:])


@dataclasses.dataclass(frozen=True)
class EstimatedState:
    """Calibrated SI state consumed by controller implementations.

    Positions are radians and velocities are radians per second. Arm sign is
    the calibrated positive encoder direction. Pendulum position is zero
    downward and pi upright, with positive direction supplied by calibration.
    Sequence and time normally identify the raw observation that produced this
    state.
    """

    schema_version: int = CONTRACT_SCHEMA_VERSION
    validity: Validity = Validity.NONE
    faults: Fault = Fault.NONE
    sequence: int = 0
    timestamp_ns: int = 0
    arm_position_rad: float = 0.0
    pendulum_position_rad: float = 0.0
    arm_velocity_rad_s: float = 0.0
    pendulum_velocity_rad_s: float = 0.0

    _WIRE = struct.Struct("<HIIQqdddd")

    def to_wire(self):
        """Encode this state in the version-2 little-endian fixture format."""
        _check_schema(self.schema_version)
        return self._WIRE.pack(
            self.schema_version,
            int(self.validity),
            int(self.faults),
            self.sequence,
            self.timestamp_ns,
            self.arm_position_rad,
            self.pendulum_position_rad,
            self.arm_velocity_rad_s,
            self.pendulum_velocity_rad_s,
        )

    @classmethod
    def from_wire(cls, payload):
        """Decode a complete supported-version estimated-state payload."""
        values = cls._WIRE.unpack(payload)
        _check_schema(values[0])
        return cls(values[0], Validity(values[1]), Fault(values[2]), *values[3:])


@dataclasses.dataclass(frozen=True)
class Action:
    """Requested or applied actuator state for one control interval.

    ``duty`` is normalized to ``[-1, 1]`` and is meaningful only for DRIVE.
    Default construction requests STANDBY with zero duty, the software-safe
    action. The diagnostic LED field is temporary vertical-slice support and
    is independent of the motor bridge mode.
    """

    schema_version: int = CONTRACT_SCHEMA_VERSION
    bridge_mode: BridgeMode = BridgeMode.STANDBY
    duty: float = 0.0
    diagnostic_led_on: bool = False

    _WIRE = struct.Struct("<HBd?")

    def to_wire(self):
        """Validate and encode this action in the explicit fixture format."""
        _check_schema(self.schema_version)
        if not -1.0 <= self.duty <= 1.0:
            raise ValueError("duty must be in [-1, 1]")
        return self._WIRE.pack(
            self.schema_version,
            int(self.bridge_mode),
            self.duty,
            self.diagnostic_led_on,
        )

    @classmethod
    def from_wire(cls, payload):
        """Decode a complete supported-version action payload."""
        values = cls._WIRE.unpack(payload)
        _check_schema(values[0])
        result = cls(values[0], BridgeMode(values[1]), values[2], values[3])
        # Reuse outbound validation so replay cannot admit a duty that this
        # version would refuse to write.
        result.to_wire()
        return result
