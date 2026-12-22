#pragma once

// Narrow, mockable ownership boundary around librobotcontrol motor functions.
// The generic backend is host-testable and never includes target-only headers.

#include <pidpendulum/interfaces.hpp>

#include <cmath>
#include <cstdint>

namespace pidpendulum {

/// Replaceable motor API used to test every H-bridge call and failure path.
class MotorDriverApi {
public:
    virtual ~MotorDriverApi() = default;
    /// Initialize all Blue motor channels using the library's default PWM rate.
    virtual int initialize() noexcept = 0;
    /// Free resources after the caller has already requested a safe state.
    virtual int cleanup() noexcept = 0;
    /// Set global TB6612 standby: nonzero disables every bridge.
    virtual int set_standby(int enabled) noexcept = 0;
    /// Apply signed normalized duty to one numbered motor channel.
    virtual int set_duty(int channel, double duty) noexcept = 0;
    /// Put one channel into the high-impedance COAST state.
    virtual int free_spin(int channel) noexcept = 0;
    /// Short one channel's terminals through the bridge for dynamic braking.
    virtual int brake(int channel) noexcept = 0;
};

/// Concrete calls into the installed librobotcontrol C API on BeagleBone Blue.
class LibrobotcontrolMotorApi final : public MotorDriverApi {
public:
    /// Forward initialization to `rc_motor_init` without translating errors.
    int initialize() noexcept override;
    /// Forward cleanup to `rc_motor_cleanup` without translating errors.
    int cleanup() noexcept override;
    /// Forward global standby control to `rc_motor_standby`.
    int set_standby(int enabled) noexcept override;
    /// Forward one channel's signed command to `rc_motor_set`.
    int set_duty(int channel, double duty) noexcept override;
    /// Forward one channel's high-impedance request to `rc_motor_free_spin`.
    int free_spin(int channel) noexcept override;
    /// Forward one channel's terminal-short request to `rc_motor_brake`.
    int brake(int channel) noexcept override;
};

/// Backend that owns one M1 driver instance and fails closed on every error.
class BlueMotorBackend final : public Backend {
public:
    /// Bind a process-lifetime API and channel; no hardware access occurs yet.
    explicit BlueMotorBackend(MotorDriverApi& api, int channel = 1,
                              int motor_polarity = 1) noexcept
        : api_(api), channel_(channel), motor_polarity_(motor_polarity)
    {
    }

    /// Attempt STANDBY and cleanup if the owner neglected explicit shutdown.
    ~BlueMotorBackend() override { shutdown(); }

    /// Prevent duplicate ownership and cleanup of the process-global driver.
    BlueMotorBackend(const BlueMotorBackend&) = delete;
    /// Prevent reassignment of process-global motor-driver ownership.
    BlueMotorBackend& operator=(const BlueMotorBackend&) = delete;

    // Initialize then immediately force COAST followed by global STANDBY. The
    // library starts channels at zero/free-spin but also releases standby, so
    // the explicit second operation is a required process startup invariant.
    bool initialize() noexcept
    {
        if (initialized_ || channel_ < 1 || channel_ > 4 ||
            (motor_polarity_ != -1 && motor_polarity_ != 1) ||
            api_.initialize() != 0) {
            return false;
        }
        initialized_ = true;
        if (!force_standby()) {
            shutdown();
            return false;
        }
        return true;
    }

    // Always attempt all three cleanup stages. Global standby is requested even
    // if channel free-spin fails, and library cleanup performs another standby.
    bool shutdown() noexcept
    {
        if (!initialized_) {
            return true;
        }
        const bool free_ok = api_.free_spin(channel_) == 0;
        const bool standby_ok = api_.set_standby(1) == 0;
        const bool cleanup_ok = api_.cleanup() == 0;
        initialized_ = false;
        return free_ok && standby_ok && cleanup_ok;
    }

    /// Advertise only the actuator; this scope backend fabricates no sensors.
    Capability capabilities() const noexcept override
    {
        return Capability::motor;
    }

    // Return identity only. The open-circuit executable supplies an explicitly
    // synthetic estimator and must never be used with a connected motor.
    RawSample acquire() noexcept override
    {
        RawSample sample {};
        sample.sequence = ++sequence_;
        return sample;
    }

    // Map all four portable bridge modes. Any malformed command or failed call
    // makes one best-effort transition to global STANDBY before returning false.
    bool apply(const Action& action) noexcept override
    {
        if (!initialized_ || action.schema_version != contract_schema_version ||
            !std::isfinite(action.duty) || action.duty < -1.0 ||
            action.duty > 1.0 ||
            (action.bridge_mode != BridgeMode::drive && action.duty != 0.0)) {
            force_standby();
            return false;
        }
        if (action.bridge_mode == BridgeMode::standby) {
            return force_standby();
        }
        if (api_.set_standby(0) != 0) {
            force_standby();
            return false;
        }
        int result = -1;
        switch (action.bridge_mode) {
        case BridgeMode::coast:
            result = api_.free_spin(channel_);
            break;
        case BridgeMode::brake:
            result = api_.brake(channel_);
            break;
        case BridgeMode::drive:
            // Controller and simulator duty remain in the calibrated arm
            // coordinate; only this hardware boundary applies wiring polarity.
            result = api_.set_duty(channel_, motor_polarity_ * action.duty);
            break;
        case BridgeMode::standby:
            break;
        }
        if (result != 0) {
            force_standby();
            return false;
        }
        return true;
    }

    /// Report whether initialize completed and cleanup has not yet run.
    bool initialized() const noexcept { return initialized_; }

private:
    /// Request channel COAST before disabling every bridge through STBY.
    bool force_standby() noexcept
    {
        const bool free_ok = api_.free_spin(channel_) == 0;
        const bool standby_ok = api_.set_standby(1) == 0;
        return free_ok && standby_ok;
    }

    MotorDriverApi& api_;
    int channel_ = 1;
    int motor_polarity_ = 1;
    bool initialized_ = false;
    std::uint64_t sequence_ = 0;
};

} // namespace pidpendulum
