#pragma once

// Allocation-free nonlinear swing-up and hybrid capture supervision.
//
// The classes in this file own no hardware, clocks, logging, IPC, or dynamic
// storage. They emit actuator intent through the common Controller interface;
// lifecycle authorization, the independent 27 rad/s safety boundary, final
// output limiting, and backend application remain downstream responsibilities.

#include <pidpendulum/balance_controller.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace pidpendulum {

/// Physical model, energy shaping, authority, and terminal swing-up limits.
struct CaptureAwareSwingUpConfig {
    double pendulum_mass_kg = 0.154;
    double pendulum_com_m = 0.065;
    double pendulum_inertia_kg_m2 = 0.00106;
    double gravity_m_s2 = 9.80665;
    double energy_gain = 1.0;
    double arm_position_gain = 0.04;
    double arm_velocity_gain = 0.01;
    double maximum_duty = 0.25;
    double maximum_duty_rate_per_s = 2.0;
    double startup_duty = 0.04;
    double startup_rate_threshold_rad_s = 0.05;
    double maximum_arm_velocity_rad_s = 15.0;
    double maximum_pendulum_velocity_rad_s = 27.0;
    double far_target_energy_scale = 1.5;
    double near_target_energy_scale = 1.0;
    double energy_transition_angle_rad = 0.5235987755982988;
};

/// Produce signed pendulum-energy feedback without owning capture transitions.
class CaptureAwareSwingUpController final : public Controller {
public:
    /// Copy immutable configuration before any real-time release occurs.
    explicit CaptureAwareSwingUpController(
        const CaptureAwareSwingUpConfig config = {}) noexcept
        : config_(config), config_valid_(valid_config(config))
    {
        reset();
    }

    /// Clear duty history and the sticky terminal abort for a new run.
    void reset() noexcept override
    {
        previous_duty_ = 0.0;
        aborted_ = !config_valid_;
    }

    /// Return whether malformed input or a speed boundary ended the run.
    bool aborted() const noexcept { return aborted_; }

    /// Return gravitational energy required to move from down to upright.
    double target_energy_j() const noexcept
    {
        return 2.0 * config_.pendulum_mass_kg * config_.gravity_m_s2 *
               config_.pendulum_com_m;
    }

    /// Return pendulum-only energy for hybrid admission diagnostics.
    double energy_j(const EstimatedState& state) const noexcept
    {
        return pendulum_energy_j(state);
    }

    /// Evaluate one bounded signed-energy release using controller-ready SI state.
    Action step(const EstimatedState& state, const double dt_s) noexcept override
    {
        if (!valid_step(state, dt_s)) {
            aborted_ = true;
        }
        if (aborted_) {
            previous_duty_ = 0.0;
            return safe_action();
        }

        const double upright_error = std::abs(wrapped_upright_error(
            state.pendulum_position_rad));
        const double target_scale =
            upright_error <= config_.energy_transition_angle_rad
                ? config_.near_target_energy_scale
                : config_.far_target_energy_scale;
        const double shaped_target_j = target_scale * target_energy_j();
        const double energy_error_fraction =
            (shaped_target_j - pendulum_energy_j(state)) / shaped_target_j;
        const double phase_rate = state.pendulum_velocity_rad_s *
                                  std::cos(state.pendulum_position_rad);

        double pump_duty = config_.startup_duty;
        if (std::abs(phase_rate) >= config_.startup_rate_threshold_rad_s) {
            // With the project's Furuta sign convention, torque opposite to
            // alpha_dot*cos(alpha) adds energy; a signed energy error removes
            // excess energy near capture instead of merely ceasing to pump.
            pump_duty = -config_.energy_gain * energy_error_fraction *
                        std::copysign(1.0, phase_rate);
        }
        const double requested = std::clamp(
            pump_duty - config_.arm_position_gain * state.arm_position_rad -
                config_.arm_velocity_gain * state.arm_velocity_rad_s,
            -config_.maximum_duty, config_.maximum_duty);
        const double maximum_change =
            config_.maximum_duty_rate_per_s * dt_s;
        const double duty = std::clamp(requested,
                                       previous_duty_ - maximum_change,
                                       previous_duty_ + maximum_change);
        previous_duty_ = duty;
        Action action {};
        action.bridge_mode = BridgeMode::drive;
        action.duty = duty;
        return action;
    }

private:
    /// Wrap a pendulum angle to the shortest signed error from upright.
    static double wrapped_upright_error(const double angle_rad) noexcept
    {
        return std::atan2(std::sin(angle_rad - pi),
                          std::cos(angle_rad - pi));
    }

    /// Compute pendulum-only kinetic plus down-relative potential energy.
    double pendulum_energy_j(const EstimatedState& state) const noexcept
    {
        const double kinetic =
            0.5 * config_.pendulum_inertia_kg_m2 *
            state.pendulum_velocity_rad_s * state.pendulum_velocity_rad_s;
        const double potential = config_.pendulum_mass_kg *
                                 config_.gravity_m_s2 * config_.pendulum_com_m *
                                 (1.0 - std::cos(state.pendulum_position_rad));
        return kinetic + potential;
    }

    /// Reject invalid observations, timing, or either configured speed bound.
    bool valid_step(const EstimatedState& state, const double dt_s) const noexcept
    {
        constexpr Validity required_positions =
            Validity::arm_position | Validity::pendulum_position;
        return config_valid_ && std::isfinite(dt_s) && dt_s > 0.0 &&
               (static_cast<std::uint32_t>(state.validity) &
                static_cast<std::uint32_t>(required_positions)) ==
                   static_cast<std::uint32_t>(required_positions) &&
               std::isfinite(state.arm_position_rad) &&
               std::isfinite(state.pendulum_position_rad) &&
               std::isfinite(state.arm_velocity_rad_s) &&
               std::isfinite(state.pendulum_velocity_rad_s) &&
               std::abs(state.arm_velocity_rad_s) <
                   config_.maximum_arm_velocity_rad_s &&
               std::abs(state.pendulum_velocity_rad_s) <
                   config_.maximum_pendulum_velocity_rad_s;
    }

    /// Validate once outside the release path; invalid input grants no authority.
    static bool valid_config(const CaptureAwareSwingUpConfig& config) noexcept
    {
        const double positive[] = {
            config.pendulum_mass_kg,
            config.pendulum_com_m,
            config.pendulum_inertia_kg_m2,
            config.gravity_m_s2,
            config.energy_gain,
            config.maximum_duty,
            config.maximum_duty_rate_per_s,
            config.maximum_arm_velocity_rad_s,
            config.maximum_pendulum_velocity_rad_s,
            config.far_target_energy_scale,
            config.near_target_energy_scale,
            config.energy_transition_angle_rad,
        };
        for (const double value : positive) {
            if (!std::isfinite(value) || value <= 0.0) {
                return false;
            }
        }
        return config.maximum_duty <= 1.0 &&
               std::isfinite(config.startup_duty) &&
               config.startup_duty >= 0.0 &&
               config.startup_duty <= config.maximum_duty &&
               std::isfinite(config.startup_rate_threshold_rad_s) &&
               config.startup_rate_threshold_rad_s >= 0.0 &&
               std::isfinite(config.arm_position_gain) &&
               config.arm_position_gain >= 0.0 &&
               std::isfinite(config.arm_velocity_gain) &&
               config.arm_velocity_gain >= 0.0 &&
               config.energy_transition_angle_rad < pi;
    }

    static constexpr double pi = 3.14159265358979323846;
    CaptureAwareSwingUpConfig config_ {};
    bool config_valid_ = false;
    double previous_duty_ = 0.0;
    bool aborted_ = false;
};

/// Capture-entry/exit hysteresis and zero-command dwell configuration.
struct SwingUpBalanceConfig {
    double capture_entry_angle_rad = 0.2617993877991494;
    double capture_entry_pendulum_rate_rad_s = 1.0;
    double capture_entry_arm_rate_rad_s = 5.0;
    double capture_exit_angle_rad = 0.3490658503988659;
    double capture_exit_pendulum_rate_rad_s = 1.5;
    double capture_exit_arm_rate_rad_s = 7.0;
    std::size_t capture_dwell_ticks = 3U;
    double capture_brake_entry_angle_rad = 0.0;
    double capture_brake_entry_pendulum_rate_rad_s = 0.0;
    double capture_brake_entry_arm_rate_rad_s = 0.0;
    double capture_brake_exit_angle_rad = 0.0;
    double capture_brake_exit_pendulum_rate_rad_s = 0.0;
    double capture_brake_exit_arm_rate_rad_s = 0.0;
    double capture_brake_gain = 0.0;
    double capture_brake_maximum_duty = 0.0;
    double capture_brake_maximum_duty_rate_per_s = 0.0;
    double capture_brake_minimum_energy_scale = 0.0;
};

/// Own SWING_UP/CAPTURE/BALANCE transitions and both concrete native children.
class SwingUpBalanceController final : public Controller {
public:
    /// Copy all child and supervisor configuration into fixed native storage.
    SwingUpBalanceController(const CaptureAwareSwingUpConfig swing_config,
                             const ObserverLqrBalanceConfig balance_config,
                             const SwingUpBalanceConfig hybrid_config = {}) noexcept
        : swing_up_(swing_config), balance_(balance_config),
          config_(hybrid_config), config_valid_(valid_config(hybrid_config))
    {
        reset();
    }

    /// Reset both children and begin a new explicitly supervised swing-up run.
    void reset() noexcept override
    {
        swing_up_.reset();
        balance_.reset();
        mode_ = config_valid_ ? ControllerMode::swing_up : ControllerMode::fault;
        capture_ticks_ = 0U;
        capture_brake_previous_duty_ = 0.0;
        first_capture_timestamp_ns_ = -1;
        balance_entry_timestamp_ns_ = -1;
        aborted_ = !config_valid_;
    }

    /// Return the mode selected after the most recent release.
    ControllerMode mode() const noexcept { return mode_; }
    /// Return whether the hybrid state machine entered sticky FAULT.
    bool aborted() const noexcept { return aborted_; }
    /// Return first CAPTURE timestamp or -1 before capture.
    std::int64_t first_capture_timestamp_ns() const noexcept
    {
        return first_capture_timestamp_ns_;
    }
    /// Return first BALANCE timestamp or -1 before balance.
    std::int64_t balance_entry_timestamp_ns() const noexcept
    {
        return balance_entry_timestamp_ns_;
    }
    /// Expose balance observer state for host diagnostics and parity tests.
    const ObserverLqrBalanceController& balance_controller() const noexcept
    {
        return balance_;
    }

    /// Advance the hybrid state machine and emit only the active child's intent.
    Action step(const EstimatedState& state, const double dt_s) noexcept override
    {
        if (!std::isfinite(dt_s) || dt_s <= 0.0 ||
            !has_positions(state)) {
            enter_fault();
        }
        const bool rates_valid = has_rates(state);
        if (mode_ == ControllerMode::fault) {
            return safe_action();
        }
        if (mode_ == ControllerMode::swing_up) {
            const bool brake_energy_ready =
                config_.capture_brake_minimum_energy_scale == 0.0 ||
                swing_up_.energy_j(state) >=
                    config_.capture_brake_minimum_energy_scale *
                        swing_up_.target_energy_j();
            if (capture_brake_enabled(config_) && rates_valid &&
                brake_energy_ready &&
                inside(state, config_.capture_brake_entry_angle_rad,
                       config_.capture_brake_entry_pendulum_rate_rad_s,
                       config_.capture_brake_entry_arm_rate_rad_s)) {
                mode_ = ControllerMode::capture;
                capture_ticks_ =
                    inside(state, config_.capture_entry_angle_rad,
                           config_.capture_entry_pendulum_rate_rad_s,
                           config_.capture_entry_arm_rate_rad_s)
                        ? 1U
                        : 0U;
                capture_brake_previous_duty_ = 0.0;
                if (first_capture_timestamp_ns_ < 0) {
                    first_capture_timestamp_ns_ = state.timestamp_ns;
                }
                return capture_brake_action(state, dt_s);
            }
            if (rates_valid && inside(state, config_.capture_entry_angle_rad,
                                      config_.capture_entry_pendulum_rate_rad_s,
                                      config_.capture_entry_arm_rate_rad_s)) {
                mode_ = ControllerMode::capture;
                capture_ticks_ = 1U;
                if (first_capture_timestamp_ns_ < 0) {
                    first_capture_timestamp_ns_ = state.timestamp_ns;
                }
                return safe_action();
            }
            const Action action = swing_up_.step(state, dt_s);
            if (swing_up_.aborted()) {
                enter_fault();
                return safe_action();
            }
            return action;
        }
        if (mode_ == ControllerMode::capture) {
            if (!rates_valid) {
                enter_fault();
                return safe_action();
            }
            if (capture_brake_enabled(config_)) {
                if (!inside(state, config_.capture_brake_exit_angle_rad,
                            config_.capture_brake_exit_pendulum_rate_rad_s,
                            config_.capture_brake_exit_arm_rate_rad_s)) {
                    swing_up_.reset();
                    mode_ = ControllerMode::swing_up;
                    capture_ticks_ = 0U;
                    capture_brake_previous_duty_ = 0.0;
                    const Action action = swing_up_.step(state, dt_s);
                    if (swing_up_.aborted()) {
                        enter_fault();
                        return safe_action();
                    }
                    return action;
                }
                if (inside(state, config_.capture_entry_angle_rad,
                           config_.capture_entry_pendulum_rate_rad_s,
                           config_.capture_entry_arm_rate_rad_s)) {
                    ++capture_ticks_;
                } else {
                    capture_ticks_ = 0U;
                }
                if (capture_ticks_ < config_.capture_dwell_ticks) {
                    return capture_brake_action(state, dt_s);
                }
            } else {
                if (!inside(state, config_.capture_exit_angle_rad,
                            config_.capture_exit_pendulum_rate_rad_s,
                            config_.capture_exit_arm_rate_rad_s)) {
                    swing_up_.reset();
                    mode_ = ControllerMode::swing_up;
                    capture_ticks_ = 0U;
                    const Action action = swing_up_.step(state, dt_s);
                    if (swing_up_.aborted()) {
                        enter_fault();
                        return safe_action();
                    }
                    return action;
                }
                ++capture_ticks_;
                if (capture_ticks_ < config_.capture_dwell_ticks) {
                    return safe_action();
                }
            }
            balance_.reset();
            mode_ = ControllerMode::balance;
            balance_entry_timestamp_ns_ = state.timestamp_ns;
        }

        const Action action = balance_.step(state, dt_s);
        if (balance_.aborted()) {
            enter_fault();
            return safe_action();
        }
        return action;
    }

private:
    /// Return whether all optional pre-LQR braking parameters are enabled.
    static bool capture_brake_enabled(const SwingUpBalanceConfig& config) noexcept
    {
        return config.capture_brake_gain > 0.0;
    }

    /// Apply a rate-opposing, saturated, slew-limited pre-capture command.
    Action capture_brake_action(const EstimatedState& state,
                                const double dt_s) noexcept
    {
        const double requested = std::clamp(
            config_.capture_brake_gain * state.pendulum_velocity_rad_s,
            -config_.capture_brake_maximum_duty,
            config_.capture_brake_maximum_duty);
        const double maximum_change =
            config_.capture_brake_maximum_duty_rate_per_s * dt_s;
        const double duty = std::clamp(
            requested, capture_brake_previous_duty_ - maximum_change,
            capture_brake_previous_duty_ + maximum_change);
        capture_brake_previous_duty_ = duty;
        Action action {};
        action.bridge_mode = BridgeMode::drive;
        action.duty = duty;
        return action;
    }

    /// Return whether both position channels required in every mode are valid.
    static bool has_positions(const EstimatedState& state) noexcept
    {
        constexpr std::uint32_t required =
            static_cast<std::uint32_t>(Validity::arm_position) |
            static_cast<std::uint32_t>(Validity::pendulum_position);
        return (static_cast<std::uint32_t>(state.validity) & required) == required;
    }

    /// Return whether capture may trust both rate channels.
    static bool has_rates(const EstimatedState& state) noexcept
    {
        constexpr std::uint32_t required =
            static_cast<std::uint32_t>(Validity::arm_velocity) |
            static_cast<std::uint32_t>(Validity::pendulum_velocity);
        return (static_cast<std::uint32_t>(state.validity) & required) == required;
    }

    /// Test one complete capture boundary with shortest upright angle error.
    static bool inside(const EstimatedState& state, const double angle,
                       const double pendulum_rate,
                       const double arm_rate) noexcept
    {
        constexpr double pi = 3.14159265358979323846;
        const double upright_error = std::abs(std::atan2(
            std::sin(state.pendulum_position_rad - pi),
            std::cos(state.pendulum_position_rad - pi)));
        return upright_error <= angle &&
               std::abs(state.pendulum_velocity_rad_s) <= pendulum_rate &&
               std::abs(state.arm_velocity_rad_s) <= arm_rate;
    }

    /// Enter sticky FAULT; only reset may start another run.
    void enter_fault() noexcept
    {
        mode_ = ControllerMode::fault;
        aborted_ = true;
    }

    /// Validate strict exit hysteresis and a nonempty zero-command dwell.
    static bool valid_config(const SwingUpBalanceConfig& config) noexcept
    {
        const double values[] = {
            config.capture_entry_angle_rad,
            config.capture_entry_pendulum_rate_rad_s,
            config.capture_entry_arm_rate_rad_s,
            config.capture_exit_angle_rad,
            config.capture_exit_pendulum_rate_rad_s,
            config.capture_exit_arm_rate_rad_s,
        };
        for (const double value : values) {
            if (!std::isfinite(value) || value <= 0.0) {
                return false;
            }
        }
        const bool base_valid =
               config.capture_exit_angle_rad < 3.14159265358979323846 &&
               config.capture_exit_angle_rad > config.capture_entry_angle_rad &&
               config.capture_exit_pendulum_rate_rad_s >
                   config.capture_entry_pendulum_rate_rad_s &&
               config.capture_exit_arm_rate_rad_s >
                   config.capture_entry_arm_rate_rad_s &&
               config.capture_dwell_ticks > 0U;
        const double brake_values[] = {
            config.capture_brake_entry_angle_rad,
            config.capture_brake_entry_pendulum_rate_rad_s,
            config.capture_brake_entry_arm_rate_rad_s,
            config.capture_brake_exit_angle_rad,
            config.capture_brake_exit_pendulum_rate_rad_s,
            config.capture_brake_exit_arm_rate_rad_s,
            config.capture_brake_gain,
            config.capture_brake_maximum_duty,
            config.capture_brake_maximum_duty_rate_per_s,
            config.capture_brake_minimum_energy_scale,
        };
        bool any_brake = false;
        for (const double value : brake_values) {
            if (!std::isfinite(value) || value < 0.0) {
                return false;
            }
            any_brake = any_brake || value > 0.0;
        }
        if (!any_brake) {
            return base_valid;
        }
        for (const double value : brake_values) {
            if (value <= 0.0) {
                return false;
            }
        }
        return base_valid &&
               config.capture_brake_entry_angle_rad <
                   config.capture_brake_exit_angle_rad &&
               config.capture_brake_entry_pendulum_rate_rad_s <
                   config.capture_brake_exit_pendulum_rate_rad_s &&
               config.capture_brake_entry_arm_rate_rad_s <
                   config.capture_brake_exit_arm_rate_rad_s &&
               config.capture_brake_exit_angle_rad <
                   3.14159265358979323846 &&
               config.capture_brake_maximum_duty <= 1.0;
    }

    CaptureAwareSwingUpController swing_up_;
    ObserverLqrBalanceController balance_;
    SwingUpBalanceConfig config_ {};
    bool config_valid_ = false;
    ControllerMode mode_ = ControllerMode::fault;
    std::size_t capture_ticks_ = 0U;
    double capture_brake_previous_duty_ = 0.0;
    std::int64_t first_capture_timestamp_ns_ = -1;
    std::int64_t balance_entry_timestamp_ns_ = -1;
    bool aborted_ = true;
};

} // namespace pidpendulum
