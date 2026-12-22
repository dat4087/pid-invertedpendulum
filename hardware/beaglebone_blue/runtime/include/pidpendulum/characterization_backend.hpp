#pragma once

// Sensor- and battery-aware composition for bounded motor characterization.
// Target-specific file descriptors and ADC calls sit behind testable interfaces.

#include <pidpendulum/motor_backend.hpp>
#include <pidpendulum/runtime.hpp>

#include <cmath>
#include <cstdint>

namespace pidpendulum {

/// Replaceable acquisition API for E1, AI0, and the Blue battery divider.
class CharacterizationSensorApi {
public:
    virtual ~CharacterizationSensorApi() = default;
    /// Open every acquisition resource without initializing motor hardware.
    virtual bool initialize() noexcept = 0;
    /// Close all opened acquisition resources after output is already safe.
    virtual bool cleanup() noexcept = 0;
    /// Read the signed E1/eQEP0 position with explicit success indication.
    virtual bool read_arm_count(std::int64_t& count) noexcept = 0;
    /// Read the unsigned 12-bit AI0 code with explicit success indication.
    virtual bool read_pendulum_adc(std::uint16_t& count) noexcept = 0;
    /// Read the motor-battery rail in volts with explicit success indication.
    virtual bool read_battery_voltage(double& voltage_v) noexcept = 0;
    /// Return current monotonic time in nanoseconds, or a negative value on error.
    virtual std::int64_t monotonic_time_ns() noexcept = 0;
};

/// Installed-image implementation using eQEP sysfs plus librobotcontrol ADC.
class BlueCharacterizationSensorApi final : public CharacterizationSensorApi {
public:
    /// Select the verified E1/eQEP0 position node; no file is opened yet.
    explicit BlueCharacterizationSensorApi(const char* eqep_position_path) noexcept;
    /// Cleanup tolerates partial initialization and may be called repeatedly.
    ~BlueCharacterizationSensorApi() override;

    /// Open E1 sysfs and initialize the IIO ADC through librobotcontrol.
    bool initialize() noexcept override;
    /// Close the ADC and E1 descriptor after acquisition has stopped.
    bool cleanup() noexcept override;
    /// Parse one complete signed decimal count from the E1 sysfs node.
    bool read_arm_count(std::int64_t& count) noexcept override;
    /// Read AI0 and reject library errors or values outside 12-bit range.
    bool read_pendulum_adc(std::uint16_t& count) noexcept override;
    /// Read the scaled onboard battery divider and reject invalid results.
    bool read_battery_voltage(double& voltage_v) noexcept override;
    /// Timestamp acquisition in the scheduler's `CLOCK_MONOTONIC` domain.
    std::int64_t monotonic_time_ns() noexcept override;

private:
    const char* eqep_position_path_ = nullptr;
    int eqep_descriptor_ = -1;
    bool adc_initialized_ = false;
};

/// Immutable voltage window required before any DRIVE action may be applied.
struct CharacterizationBackendConfig {
    double minimum_battery_voltage_v = 6.5;
    double maximum_battery_voltage_v = 8.5;
    /// Consecutive invalid voltage samples required after a known-good sample.
    std::uint32_t battery_trip_samples = 2;
};

/// Acquire E1/AI0/battery and delegate already-limited actions to M1.
class BlueCharacterizationBackend final : public Backend {
public:
    /// Bind process-lifetime collaborators; initialize sensors before motor I/O.
    BlueCharacterizationBackend(BlueMotorBackend& motor,
                                CharacterizationSensorApi& sensors,
                                CharacterizationBackendConfig config) noexcept
        : motor_(motor), sensors_(sensors), config_(sanitize(config))
    {
    }

    /// Force motor shutdown before releasing acquisition resources.
    ~BlueCharacterizationBackend() override { shutdown(); }
    /// Prevent duplicate ownership of process-global ADC and motor resources.
    BlueCharacterizationBackend(const BlueCharacterizationBackend&) = delete;
    /// Prevent reassignment of process-global hardware ownership.
    BlueCharacterizationBackend& operator=(const BlueCharacterizationBackend&) =
        delete;

    // Motor initialization is deliberately last. Any sensor startup failure
    // therefore occurs before the library can release the H-bridge STBY input.
    bool initialize() noexcept
    {
        if (initialized_ || !sensors_.initialize()) {
            return false;
        }
        sensors_initialized_ = true;
        if (!motor_.initialize()) {
            sensors_.cleanup();
            sensors_initialized_ = false;
            return false;
        }
        initialized_ = true;
        battery_safe_ = false;
        battery_previously_safe_ = false;
        battery_out_of_range_samples_ = 0;
        return true;
    }

    /// Make M1 safe first, then close ADC/eQEP acquisition resources.
    bool shutdown() noexcept
    {
        const bool motor_ok = motor_.shutdown();
        bool sensors_ok = true;
        if (sensors_initialized_) {
            sensors_ok = sensors_.cleanup();
        }
        initialized_ = false;
        sensors_initialized_ = false;
        battery_safe_ = false;
        battery_previously_safe_ = false;
        battery_out_of_range_samples_ = 0;
        return motor_ok && sensors_ok;
    }

    /// Report precisely the facilities sampled or controlled by this backend.
    Capability capabilities() const noexcept override
    {
        return Capability::motor | Capability::arm_encoder |
               Capability::pendulum_adc | Capability::battery_voltage;
    }

    // Acquire each channel once. Partial failures remain visible through field
    // validity and latch sensor_invalid; values are never replaced with zeros.
    RawSample acquire() noexcept override
    {
        RawSample sample {};
        sample.sequence = ++sequence_;
        sample.timestamp_ns = sensors_.monotonic_time_ns();
        if (!initialized_ || sample.timestamp_ns < 0) {
            sample.faults = Fault::backend_error;
            battery_safe_ = false;
            return sample;
        }
        std::int64_t arm_count = 0;
        std::uint16_t pendulum_count = 0;
        double battery_voltage = 0.0;
        if (sensors_.read_arm_count(arm_count)) {
            sample.arm_encoder_count = arm_count;
            sample.validity = sample.validity | Validity::arm_encoder;
        }
        if (sensors_.read_pendulum_adc(pendulum_count)) {
            sample.pendulum_adc_count = pendulum_count;
            sample.validity = sample.validity | Validity::pendulum_adc;
        }
        if (sensors_.read_battery_voltage(battery_voltage) &&
            std::isfinite(battery_voltage)) {
            sample.battery_voltage_v = battery_voltage;
            sample.validity = sample.validity | Validity::battery_voltage;
            const bool in_range =
                battery_voltage >= config_.minimum_battery_voltage_v &&
                battery_voltage <= config_.maximum_battery_voltage_v;
            if (in_range) {
                battery_previously_safe_ = true;
                battery_out_of_range_samples_ = 0;
                battery_safe_ = true;
            } else if (battery_previously_safe_ &&
                       battery_out_of_range_samples_ + 1U <
                           config_.battery_trip_samples) {
                // One isolated ADC/switching transient does not revoke DRIVE;
                // a second consecutive violation trips within the next 5 ms.
                ++battery_out_of_range_samples_;
                battery_safe_ = true;
            } else {
                if (battery_out_of_range_samples_ < config_.battery_trip_samples) {
                    ++battery_out_of_range_samples_;
                }
                battery_safe_ = false;
            }
        } else {
            battery_safe_ = false;
        }
        const Validity required = Validity::arm_encoder |
                                  Validity::pendulum_adc |
                                  Validity::battery_voltage;
        if ((static_cast<std::uint32_t>(sample.validity) &
             static_cast<std::uint32_t>(required)) !=
                static_cast<std::uint32_t>(required) ||
            !battery_safe_) {
            sample.faults = sample.faults | Fault::sensor_invalid;
        }
        return sample;
    }

    // Refuse DRIVE before a same-process acquisition has established an in-range
    // battery. Safe bridge modes remain available for cleanup after sensor loss.
    bool apply(const Action& action) noexcept override
    {
        if (action.bridge_mode == BridgeMode::drive && !battery_safe_) {
            motor_.apply(safe_action());
            return false;
        }
        return motor_.apply(action);
    }

private:
    /// Convert malformed voltage bounds into an impossible, fail-closed window.
    static CharacterizationBackendConfig sanitize(
        CharacterizationBackendConfig config) noexcept
    {
        if (!std::isfinite(config.minimum_battery_voltage_v) ||
            !std::isfinite(config.maximum_battery_voltage_v) ||
            config.minimum_battery_voltage_v <= 0.0 ||
            config.maximum_battery_voltage_v <=
                config.minimum_battery_voltage_v ||
            config.battery_trip_samples < 1U ||
            config.battery_trip_samples > 10U) {
            config.minimum_battery_voltage_v = 1.0;
            config.maximum_battery_voltage_v = 0.0;
            config.battery_trip_samples = 1U;
        }
        return config;
    }

    BlueMotorBackend& motor_;
    CharacterizationSensorApi& sensors_;
    CharacterizationBackendConfig config_ {};
    bool initialized_ = false;
    bool sensors_initialized_ = false;
    bool battery_safe_ = false;
    bool battery_previously_safe_ = false;
    std::uint32_t battery_out_of_range_samples_ = 0;
    std::uint64_t sequence_ = 0;
};

/// Convert calibrated E1 counts into position and filtered finite differences.
class ArmCharacterizationEstimator final : public Estimator {
public:
    /// Select measured encoder resolution and a positive low-pass cutoff.
    explicit ArmCharacterizationEstimator(
        const double counts_per_revolution = 1080.0,
        const double velocity_cutoff_hz = 8.0) noexcept
        : counts_per_revolution_(counts_per_revolution),
          velocity_cutoff_hz_(velocity_cutoff_hz)
    {
    }

    /// Forget the arbitrary startup zero and all derivative/filter history.
    void reset() noexcept override
    {
        have_previous_ = false;
        zero_count_ = 0;
        previous_count_ = 0;
        filtered_velocity_rad_s_ = 0.0;
    }

    // The first valid count establishes relative zero and position only. Every
    // later valid count adds velocity using measured dt; invalid input remains
    // invalid so the runtime safety supervisor can latch it before DRIVE.
    EstimatedState update(const RawSample& sample, const double dt_s) noexcept override
    {
        EstimatedState state {};
        state.sequence = sample.sequence;
        state.timestamp_ns = sample.timestamp_ns;
        state.faults = sample.faults;
        if (!valid_configuration() || !std::isfinite(dt_s) || dt_s <= 0.0 ||
            !has_validity(sample.validity, Validity::arm_encoder)) {
            state.faults = state.faults | Fault::sensor_invalid;
            return state;
        }
        if (!have_previous_) {
            zero_count_ = sample.arm_encoder_count;
            previous_count_ = sample.arm_encoder_count;
            have_previous_ = true;
            state.validity = Validity::arm_position;
            return state;
        }
        const std::int64_t relative = sample.arm_encoder_count - zero_count_;
        const std::int64_t delta = sample.arm_encoder_count - previous_count_;
        const double radians_per_count =
            2.0 * std::acos(-1.0) / counts_per_revolution_;
        const double raw_velocity =
            static_cast<double>(delta) * radians_per_count / dt_s;
        const double alpha = 1.0 - std::exp(
                                       -2.0 * std::acos(-1.0) *
                                       velocity_cutoff_hz_ * dt_s);
        filtered_velocity_rad_s_ +=
            alpha * (raw_velocity - filtered_velocity_rad_s_);
        previous_count_ = sample.arm_encoder_count;
        state.arm_position_rad = static_cast<double>(relative) * radians_per_count;
        state.arm_velocity_rad_s = filtered_velocity_rad_s_;
        state.validity = Validity::arm_position | Validity::arm_velocity;
        return state;
    }

private:
    /// Reject nonphysical calibration without allowing a divide-by-zero path.
    bool valid_configuration() const noexcept
    {
        return std::isfinite(counts_per_revolution_) &&
               counts_per_revolution_ > 0.0 &&
               std::isfinite(velocity_cutoff_hz_) && velocity_cutoff_hz_ > 0.0;
    }

    double counts_per_revolution_ = 1080.0;
    double velocity_cutoff_hz_ = 8.0;
    bool have_previous_ = false;
    std::int64_t zero_count_ = 0;
    std::int64_t previous_count_ = 0;
    double filtered_velocity_rad_s_ = 0.0;
};

} // namespace pidpendulum
