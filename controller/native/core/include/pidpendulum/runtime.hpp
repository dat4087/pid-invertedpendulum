#pragma once

// Allocation-free building blocks for the native control runtime.
//
// These classes contain no clocks, hardware access, IPC, logging, or dynamic
// allocation. The future daemon will gather runtime events and samples, call
// these objects in the fixed pipeline order documented in interfaces.hpp, and
// apply only the final limited action to its backend.

#include <pidpendulum/interfaces.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace pidpendulum {

// Process lifecycle is deliberately separate from ControllerMode. Boot and
// shutdown describe native process ownership, not portable control-law modes,
// and therefore do not require a shared contract-schema change.
/// Native process states that determine whether motor intent may propagate.
enum class RuntimeState : std::uint8_t {
    boot = 0,
    disarmed = 1,
    armed_manual = 2,
    fault = 3,
    shutdown = 4,
};

/// Construct a zero-duty, diagnostic-off action for a non-DRIVE safe mode.
constexpr Action safe_action(const BridgeMode mode = BridgeMode::standby) noexcept
{
    Action action {};
    action.bridge_mode = mode;
    action.duty = 0.0;
    action.diagnostic_led_on = false;
    return action;
}

/// Own fail-closed process lifecycle and latched runtime fault causes.
class ModeManager {
public:
    /// Return the current lifecycle state without changing authorization.
    RuntimeState state() const noexcept { return state_; }
    /// Return every runtime fault accumulated since the last authorized reset.
    Fault latched_faults() const noexcept { return latched_faults_; }

    // Boot completion never arms output. Explicit arming remains a separate
    // operation after configuration, capability, and self-test checks.
    bool complete_boot(const bool self_test_passed) noexcept
    {
        if (state_ != RuntimeState::boot) {
            return false;
        }
        if (!self_test_passed) {
            enter_fault(Fault::backend_error);
            return false;
        }
        state_ = RuntimeState::disarmed;
        return true;
    }

    // Grant manual authority only from a clean disarmed state after the daemon
    // has combined its capability, self-test, lease, and operator checks.
    bool arm_manual(const bool prerequisites_satisfied) noexcept
    {
        if (state_ != RuntimeState::disarmed || !prerequisites_satisfied ||
            latched_faults_ != Fault::none) {
            return false;
        }
        state_ = RuntimeState::armed_manual;
        return true;
    }

    // Remove manual authority without clearing faults or entering shutdown.
    bool disarm() noexcept
    {
        if (state_ != RuntimeState::armed_manual) {
            return false;
        }
        state_ = RuntimeState::disarmed;
        return true;
    }

    /// Latch a diagnosed cause and revoke authority unless already shut down.
    void enter_fault(const Fault cause) noexcept
    {
        // A fault with no cause would make diagnostics and recovery ambiguous.
        // Treat it as a backend failure rather than silently entering a state
        // that cannot explain why motor authority was removed.
        latched_faults_ = latched_faults_ |
                          (cause == Fault::none ? Fault::backend_error : cause);
        if (state_ != RuntimeState::shutdown) {
            state_ = RuntimeState::fault;
        }
    }

    // Faults may be cleared only while already fail-safe. The daemon will call
    // this after an explicit operator reset and repeated prerequisite checks.
    bool reset_faults(const bool reset_authorized) noexcept
    {
        if (state_ != RuntimeState::fault || !reset_authorized) {
            return false;
        }
        latched_faults_ = Fault::none;
        state_ = RuntimeState::disarmed;
        return true;
    }

    /// Irreversibly remove authority for the remaining process lifetime.
    void begin_shutdown() noexcept { state_ = RuntimeState::shutdown; }

    /// Report whether the current lifecycle state permits motor intent.
    bool motor_output_permitted() const noexcept
    {
        return state_ == RuntimeState::armed_manual &&
               latched_faults_ == Fault::none;
    }

    // Keep lifecycle authorization in the action pipeline rather than relying
    // on every daemon call site to remember a separate boolean check.
    Action authorize(const Action& requested) const noexcept
    {
        return motor_output_permitted() ? requested : safe_action();
    }

private:
    RuntimeState state_ = RuntimeState::boot;
    Fault latched_faults_ = Fault::none;
};

/// State requirements and safe bridge response used by the supervisor.
struct SafetyPolicy {
    // Phase 3 manual operation requires all state components. Later experiment
    // profiles may narrow this mask for sensor-specific characterization.
    Validity required_validity =
        Validity::arm_position | Validity::pendulum_position |
        Validity::arm_velocity | Validity::pendulum_velocity;
    BridgeMode fault_bridge_mode = BridgeMode::standby;
    // Absolute pendulum-rate boundary enforced independently of the selected
    // controller. Infinity disables the check for diagnostic compositions that
    // have not opted into a characterized rate envelope.
    double maximum_pendulum_velocity_rad_s =
        std::numeric_limits<double>::infinity();
};

/// Latch invalid state/schema/upstream faults and substitute a safe action.
class StateSafetySupervisor final : public SafetySupervisor {
public:
    /// Copy and sanitize policy so DRIVE can never become a fault response.
    explicit StateSafetySupervisor(const SafetyPolicy policy = {}) noexcept
        : policy_(sanitize(policy))
    {
    }

    /// Clear supervisor faults; callers may do this only while disarmed.
    void reset() noexcept override { latched_faults_ = Fault::none; }

    // Validate required state and intent contracts, then either preserve intent
    // or return the configured safe action. A failure remains latched.
    Action filter(const EstimatedState& state,
                  const Action& requested) noexcept override
    {
        if (state.schema_version != contract_schema_version ||
            requested.schema_version != contract_schema_version) {
            latch(Fault::backend_error);
        }
        if (!supports_validity(state.validity, policy_.required_validity)) {
            latch(Fault::sensor_invalid);
        }
        if (!required_values_are_finite(state, policy_.required_validity)) {
            latch(Fault::sensor_invalid);
        }
        // Compare only a valid finite velocity. Missing/non-finite state is
        // already diagnosed above as sensor_invalid; it must not be mislabeled
        // as a physical overspeed event as well.
        if (has_validity(state.validity, Validity::pendulum_velocity) &&
            std::isfinite(state.pendulum_velocity_rad_s) &&
            std::abs(state.pendulum_velocity_rad_s) >=
                policy_.maximum_pendulum_velocity_rad_s) {
            latch(Fault::limit_exceeded);
        }
        latched_faults_ = latched_faults_ | state.faults;
        if (latched_faults_ != Fault::none) {
            return safe_action(policy_.fault_bridge_mode);
        }
        return requested;
    }

    /// Return every safety cause accumulated since reset.
    Fault latched_faults() const noexcept override { return latched_faults_; }
    /// Report whether filtering has entered its latched fail-safe condition.
    bool faulted() const noexcept { return latched_faults_ != Fault::none; }

private:
    /// Replace an unsafe DRIVE fault response with fail-closed STANDBY.
    static constexpr SafetyPolicy sanitize(SafetyPolicy policy) noexcept
    {
        // DRIVE is never a safe fault response. Reject it locally even if an
        // upstream configuration validator should already have done so.
        if (policy.fault_bridge_mode == BridgeMode::drive) {
            policy.fault_bridge_mode = BridgeMode::standby;
        }
        if (std::isnan(policy.maximum_pendulum_velocity_rad_s) ||
            policy.maximum_pendulum_velocity_rad_s <= 0.0) {
            // Invalid limits fail closed: every finite valid velocity meets a
            // zero bound, preventing malformed configuration from authorizing
            // output with an unknown safety envelope.
            policy.maximum_pendulum_velocity_rad_s = 0.0;
        }
        return policy;
    }

    /// Return whether every policy-required validity bit is present.
    static constexpr bool supports_validity(const Validity available,
                                            const Validity required) noexcept
    {
        return (static_cast<std::uint32_t>(available) &
                static_cast<std::uint32_t>(required)) ==
               static_cast<std::uint32_t>(required);
    }

    /// Verify finiteness only for numeric fields required by this policy.
    static bool required_values_are_finite(const EstimatedState& state,
                                           const Validity required) noexcept
    {
        return (!has_validity(required, Validity::arm_position) ||
                std::isfinite(state.arm_position_rad)) &&
               (!has_validity(required, Validity::pendulum_position) ||
                std::isfinite(state.pendulum_position_rad)) &&
               (!has_validity(required, Validity::arm_velocity) ||
                std::isfinite(state.arm_velocity_rad_s)) &&
               (!has_validity(required, Validity::pendulum_velocity) ||
                std::isfinite(state.pendulum_velocity_rad_s));
    }

    /// Accumulate a fault without permitting a later valid sample to clear it.
    void latch(const Fault cause) noexcept
    {
        latched_faults_ = latched_faults_ | cause;
    }

    SafetyPolicy policy_ {};
    Fault latched_faults_ = Fault::none;
};

/// Final normalized-duty magnitude and rate limits in duty units per second.
struct OutputLimits {
    double maximum_duty = 0.0;
    // Maximum absolute duty change per second. Zero prohibits DRIVE authority.
    double maximum_duty_slew_per_s = 0.0;
    // Zero disables bus normalization. When enabled, controller duty is
    // interpreted at nominal_bus_voltage_v and converted using measured bus.
    double nominal_bus_voltage_v = 0.0;
    double minimum_bus_voltage_v = 0.0;
    double maximum_bus_voltage_v = 0.0;
};

/// Apply the final duty clamp and slew limit immediately before backend I/O.
class DutyOutputLimiter final : public OutputLimiter {
public:
    /// Sanitize invalid configuration to zero authority rather than guessing.
    explicit DutyOutputLimiter(const OutputLimits limits) noexcept
        : limits_(sanitize(limits))
    {
    }

    /// Forget prior DRIVE output so any later re-arm ramps upward from zero.
    void reset() noexcept override
    {
        previous_duty_ = 0.0;
        previous_was_drive_ = false;
        measured_bus_voltage_v_ = 0.0;
        bus_voltage_valid_ = false;
    }

    /// Retain one valid in-range bus observation for the current release only.
    void observe_raw_sample(const RawSample& sample) noexcept override
    {
        bus_voltage_valid_ = false;
        if (limits_.nominal_bus_voltage_v == 0.0) {
            return;
        }
        if (has_validity(sample.validity, Validity::battery_voltage) &&
            std::isfinite(sample.battery_voltage_v) &&
            sample.battery_voltage_v >= limits_.minimum_bus_voltage_v &&
            sample.battery_voltage_v <= limits_.maximum_bus_voltage_v) {
            measured_bus_voltage_v_ = sample.battery_voltage_v;
            bus_voltage_valid_ = true;
        }
    }

    // Normalize non-DRIVE duty and fail safe on malformed actions or timing;
    // otherwise clamp magnitude before applying the configured slew rate.
    Action apply_limits(const Action& permitted, const double dt_s) noexcept override
    {
        if (permitted.schema_version != contract_schema_version ||
            !valid_bridge_mode(permitted.bridge_mode) ||
            !std::isfinite(permitted.duty) || !std::isfinite(dt_s) ||
            dt_s <= 0.0) {
            reset();
            return safe_action();
        }

        if (permitted.bridge_mode != BridgeMode::drive) {
            // Non-DRIVE modes have no meaningful duty. Resetting history makes
            // every later re-arm ramp from zero instead of stale authority.
            reset();
            Action result = permitted;
            result.duty = 0.0;
            return result;
        }

        if (limits_.nominal_bus_voltage_v > 0.0 && !bus_voltage_valid_) {
            reset();
            return safe_action();
        }

        const double normalized = limits_.nominal_bus_voltage_v > 0.0
            ? permitted.duty * limits_.nominal_bus_voltage_v /
                  measured_bus_voltage_v_
            : permitted.duty;
        const double bounded = std::clamp(
            normalized, -limits_.maximum_duty, limits_.maximum_duty);
        const double starting_duty = previous_was_drive_ ? previous_duty_ : 0.0;
        const double maximum_change = limits_.maximum_duty_slew_per_s * dt_s;
        const double limited = std::clamp(
            bounded, starting_duty - maximum_change,
            starting_duty + maximum_change);
        Action result = permitted;
        result.duty = limited;
        previous_duty_ = limited;
        previous_was_drive_ = true;
        return result;
    }

private:
    /// Recognize only bridge values defined by the shared contract schema.
    static constexpr bool valid_bridge_mode(const BridgeMode mode) noexcept
    {
        return mode == BridgeMode::standby || mode == BridgeMode::coast ||
               mode == BridgeMode::brake || mode == BridgeMode::drive;
    }

    /// Convert malformed limiter configuration into conservative zero authority.
    static OutputLimits sanitize(OutputLimits limits) noexcept
    {
        if (!std::isfinite(limits.maximum_duty) || limits.maximum_duty < 0.0) {
            limits.maximum_duty = 0.0;
        }
        if (!std::isfinite(limits.maximum_duty_slew_per_s) ||
            limits.maximum_duty_slew_per_s < 0.0) {
            limits.maximum_duty_slew_per_s = 0.0;
        }
        limits.maximum_duty = std::min(limits.maximum_duty, 1.0);
        const bool normalization_disabled =
            limits.nominal_bus_voltage_v == 0.0 &&
            limits.minimum_bus_voltage_v == 0.0 &&
            limits.maximum_bus_voltage_v == 0.0;
        const bool normalization_valid =
            std::isfinite(limits.nominal_bus_voltage_v) &&
            std::isfinite(limits.minimum_bus_voltage_v) &&
            std::isfinite(limits.maximum_bus_voltage_v) &&
            limits.nominal_bus_voltage_v > 0.0 &&
            limits.minimum_bus_voltage_v > 0.0 &&
            limits.maximum_bus_voltage_v >= limits.nominal_bus_voltage_v &&
            limits.nominal_bus_voltage_v >= limits.minimum_bus_voltage_v;
        if (!normalization_disabled && !normalization_valid) {
            limits.maximum_duty = 0.0;
            limits.nominal_bus_voltage_v = 0.0;
            limits.minimum_bus_voltage_v = 0.0;
            limits.maximum_bus_voltage_v = 0.0;
        }
        return limits;
    }

    OutputLimits limits_ {};
    double previous_duty_ = 0.0;
    bool previous_was_drive_ = false;
    double measured_bus_voltage_v_ = 0.0;
    bool bus_voltage_valid_ = false;
};

/// Preserve upstream requested-action telemetry while forcing final STANDBY.
class StandbyOutputLimiter final : public OutputLimiter {
public:
    /// This stateless limiter has no output history to clear.
    void reset() noexcept override { }

    // Shadow-controller runtimes use this as the final independent authority
    // barrier. Controller and safety intent remains visible in earlier runtime
    // pipeline fields, but no bridge mode or duty can reach the backend.
    Action apply_limits(const Action&, double) noexcept override
    {
        return safe_action();
    }
};

/// Controller implementation that requests STANDBY for every input.
class DisabledController final : public Controller {
public:
    /// Disabled control has no internal state to clear.
    void reset() noexcept override { }
    /// Ignore state and timing because output always remains safely disabled.
    Action step(const EstimatedState&, double) noexcept override
    {
        return safe_action();
    }
};

/// Hold operator test intent for later lifecycle, safety, and limiter filtering.
class ManualController final : public Controller {
public:
    /// Disable output and erase the last operator duty request.
    void reset() noexcept override
    {
        enabled_ = false;
        requested_duty_ = 0.0;
    }

    // Store intent without clamping it: the final limiter must remain the one
    // authoritative location for magnitude and slew constraints.
    void set_request(const double duty, const bool enabled) noexcept
    {
        requested_duty_ = duty;
        enabled_ = enabled;
    }

    // Emit DRIVE only for enabled, finite intent and a valid positive interval;
    // malformed input returns STANDBY before it reaches the safety pipeline.
    Action step(const EstimatedState&, const double dt_s) noexcept override
    {
        if (!enabled_ || !std::isfinite(requested_duty_) ||
            !std::isfinite(dt_s) || dt_s <= 0.0) {
            return safe_action();
        }
        Action action {};
        action.bridge_mode = BridgeMode::drive;
        action.duty = requested_duty_;
        return action;
    }

private:
    double requested_duty_ = 0.0;
    bool enabled_ = false;
};

/// Immutable bounds for one characterization pulse owned by native code.
struct BoundedPulseConfig {
    /// Signed normalized DRIVE request before the independent output limiter.
    double duty = 0.0;
    /// Maximum cumulative DRIVE time; it may never exceed this bound.
    double duration_s = 0.0;
    /// Absolute arm-speed trip threshold evaluated before every DRIVE request.
    double maximum_abs_arm_speed_rad_s = 0.0;
    /// Electrical state requested after completion or a local abort.
    BridgeMode terminal_bridge_mode = BridgeMode::standby;
};

/// Allocation-free, one-shot pulse whose duration cannot be extended by IPC.
class BoundedPulseController final : public Controller {
public:
    /// Validate immutable recipe bounds once; invalid recipes remain disabled.
    explicit BoundedPulseController(const BoundedPulseConfig config) noexcept
        : config_(config), valid_(valid_config(config))
    {
    }

    /// Re-arm the same immutable one-shot recipe from zero elapsed DRIVE time.
    void reset() noexcept override
    {
        elapsed_drive_s_ = 0.0;
        complete_ = false;
        aborted_ = false;
    }

    // Emit DRIVE only while the next complete control interval fits inside the
    // native duration bound and measured speed remains below its trip limit.
    // Once complete or aborted, no later sample can resume this pulse; a safe
    // disarmed reset is required before another operator-authorized run.
    Action step(const EstimatedState& state, const double dt_s) noexcept override
    {
        if (!valid_ || complete_ || aborted_ || !std::isfinite(dt_s) ||
            dt_s <= 0.0) {
            if (!valid_ || !std::isfinite(dt_s) || dt_s <= 0.0) {
                aborted_ = true;
            }
            return terminal_action();
        }
        if (!has_validity(state.validity, Validity::arm_velocity) ||
            !std::isfinite(state.arm_velocity_rad_s) ||
            std::abs(state.arm_velocity_rad_s) >=
                config_.maximum_abs_arm_speed_rad_s) {
            aborted_ = true;
            return terminal_action();
        }
        // Refuse a fractional final interval. This guarantees cumulative DRIVE
        // authority never exceeds duration_s even when timing does not divide it.
        if (elapsed_drive_s_ + dt_s > config_.duration_s + 1.0e-12) {
            complete_ = true;
            return terminal_action();
        }
        Action action {};
        action.bridge_mode = BridgeMode::drive;
        action.duty = config_.duty;
        elapsed_drive_s_ += dt_s;
        return action;
    }

    /// Report normal exhaustion of the configured cumulative DRIVE duration.
    bool complete() const noexcept { return complete_; }
    /// Report malformed timing, invalid state, overspeed, or invalid recipe.
    bool aborted() const noexcept { return aborted_; }
    /// Return cumulative time for which this controller requested DRIVE.
    double elapsed_drive_s() const noexcept { return elapsed_drive_s_; }

private:
    /// Accept only finite, nonzero, conservative one-shot recipe parameters.
    static bool valid_config(const BoundedPulseConfig& config) noexcept
    {
        const bool safe_terminal =
            config.terminal_bridge_mode == BridgeMode::standby ||
            config.terminal_bridge_mode == BridgeMode::coast ||
            config.terminal_bridge_mode == BridgeMode::brake;
        return std::isfinite(config.duty) && config.duty != 0.0 &&
               std::abs(config.duty) <= 1.0 &&
               std::isfinite(config.duration_s) && config.duration_s > 0.0 &&
               std::isfinite(config.maximum_abs_arm_speed_rad_s) &&
               config.maximum_abs_arm_speed_rad_s > 0.0 && safe_terminal;
    }

    /// Build a zero-duty terminal action without permitting DRIVE as fallback.
    Action terminal_action() const noexcept
    {
        return safe_action(valid_ ? config_.terminal_bridge_mode
                                  : BridgeMode::standby);
    }

    BoundedPulseConfig config_ {};
    bool valid_ = false;
    double elapsed_drive_s_ = 0.0;
    bool complete_ = false;
    bool aborted_ = false;
};

/// Immutable timing and authority for DRIVE followed by measured free decay.
struct DriveThenTerminalConfig {
    /// Signed normalized DRIVE request during the powered plateau.
    double duty = 0.0;
    /// Native-monotonic duration of the powered plateau in seconds.
    double drive_duration_s = 0.0;
    /// Native-monotonic duration of the COAST or BRAKE observation in seconds.
    double terminal_duration_s = 0.0;
    /// Absolute arm-speed trip threshold enforced throughout both phases.
    double maximum_abs_arm_speed_rad_s = 0.0;
    /// Non-DRIVE electrical state held throughout the observation phase.
    BridgeMode terminal_bridge_mode = BridgeMode::standby;
};

/// Allocation-free native owner of a powered plateau and terminal decay.
class DriveThenTerminalController final : public Controller {
public:
    /// Validate all immutable phase bounds before any action can be emitted.
    explicit DriveThenTerminalController(
        const DriveThenTerminalConfig config) noexcept
        : config_(config), valid_(valid_config(config))
    {
    }

    /// Re-arm both phases from zero only during a disarmed runtime reset.
    void reset() noexcept override
    {
        elapsed_drive_s_ = 0.0;
        elapsed_terminal_s_ = 0.0;
        complete_ = false;
        aborted_ = false;
    }

    /// Hold each phase for complete control intervals without IPC timing.
    Action step(const EstimatedState& state, const double dt_s) noexcept override
    {
        if (!valid_ || complete_ || aborted_ || !std::isfinite(dt_s) ||
            dt_s <= 0.0) {
            if (!valid_ || !std::isfinite(dt_s) || dt_s <= 0.0) {
                aborted_ = true;
            }
            return safe_action();
        }
        if (!has_validity(state.validity, Validity::arm_velocity) ||
            !std::isfinite(state.arm_velocity_rad_s) ||
            std::abs(state.arm_velocity_rad_s) >=
                config_.maximum_abs_arm_speed_rad_s) {
            aborted_ = true;
            return safe_action();
        }
        if (elapsed_drive_s_ + dt_s <=
            config_.drive_duration_s + 1.0e-12) {
            Action action {};
            action.bridge_mode = BridgeMode::drive;
            action.duty = config_.duty;
            elapsed_drive_s_ += dt_s;
            return action;
        }
        if (elapsed_terminal_s_ + dt_s <=
            config_.terminal_duration_s + 1.0e-12) {
            elapsed_terminal_s_ += dt_s;
            return safe_action(config_.terminal_bridge_mode);
        }
        complete_ = true;
        return safe_action();
    }

    /// Report completion of both the DRIVE and terminal measurement phases.
    bool complete() const noexcept { return complete_; }
    /// Report invalid configuration, timing, state, or measured overspeed.
    bool aborted() const noexcept { return aborted_; }
    /// Return cumulative powered time for status compatibility and auditing.
    double elapsed_drive_s() const noexcept { return elapsed_drive_s_; }
    /// Return cumulative native-owned COAST or BRAKE observation time.
    double elapsed_terminal_s() const noexcept { return elapsed_terminal_s_; }

private:
    /// Accept only finite positive bounds and an actual decay bridge mode.
    static bool valid_config(const DriveThenTerminalConfig& config) noexcept
    {
        const bool measured_terminal =
            config.terminal_bridge_mode == BridgeMode::coast ||
            config.terminal_bridge_mode == BridgeMode::brake;
        return std::isfinite(config.duty) && config.duty != 0.0 &&
               std::abs(config.duty) <= 1.0 &&
               std::isfinite(config.drive_duration_s) &&
               config.drive_duration_s > 0.0 &&
               std::isfinite(config.terminal_duration_s) &&
               config.terminal_duration_s > 0.0 &&
               std::isfinite(config.maximum_abs_arm_speed_rad_s) &&
               config.maximum_abs_arm_speed_rad_s > 0.0 && measured_terminal;
    }

    DriveThenTerminalConfig config_ {};
    bool valid_ = false;
    double elapsed_drive_s_ = 0.0;
    double elapsed_terminal_s_ = 0.0;
    bool complete_ = false;
    bool aborted_ = false;
};

} // namespace pidpendulum
