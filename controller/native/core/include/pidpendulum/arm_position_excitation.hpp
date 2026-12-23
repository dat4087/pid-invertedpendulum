#pragma once

// Allocation-free arm trajectory and position-hold controller for automated
// pendulum free-decay experiments. Hardware admission, logging, settling, and
// repeated-trial sequencing remain outside this control law.

#include <pidpendulum/runtime.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace pidpendulum {

/// Immutable timing, feedback, and authority bounds for one excitation.
struct ArmPositionExcitationConfig {
    double sample_period_s = 0.005;
    double excursion_rad = 0.2617993877991494;
    double outbound_duration_s = 0.75;
    double return_duration_s = 0.75;
    double position_gain_duty_per_rad = 0.30;
    double velocity_gain_duty_per_rad_s = 0.05;
    // Directional static-friction boost applied only while starting motion;
    // zero preserves a conventional PD controller.
    double positive_breakaway_duty = 0.0;
    double negative_breakaway_duty = 0.0;
    double breakaway_activation_error_rad = 0.0;
    // Measured travel that proves static friction has been overcome. The boost
    // is removed after this displacement instead of remaining active in motion.
    double breakaway_release_motion_rad = 0.005817764173314432;
    // Re-arm only after the arm remains nearly stationary with unresolved
    // error; this handles a second static-friction stop without continuous boost.
    double breakaway_rearm_stationary_s = 0.10;
    double breakaway_stationary_velocity_rad_s = 0.05;
    double maximum_duty = 0.15;
    double maximum_duty_rate_per_s = 1.0;
    double maximum_position_error_rad = 0.35;
    double maximum_arm_velocity_rad_s = 3.5;
};

/// Observable phase used by the experiment runner and native telemetry.
enum class ArmExcitationPhase : std::uint8_t {
    outbound = 0,
    returning = 1,
    holding = 2,
    aborted = 3,
};

/// Follow a minimum-jerk out-and-back reference, then hold the initial angle.
class ArmPositionExcitationController final : public Controller {
public:
    /// Copy and validate configuration before any real-time calls are possible.
    explicit ArmPositionExcitationController(
        const ArmPositionExcitationConfig& config) noexcept
        : config_(config), config_valid_(valid_config(config))
    {
        reset();
    }

    /// Forget the captured arm reference, phase time, and prior duty request.
    void reset() noexcept override
    {
        reference_rad_ = 0.0;
        target_position_rad_ = 0.0;
        target_velocity_rad_s_ = 0.0;
        elapsed_s_ = 0.0;
        previous_duty_ = 0.0;
        breakaway_origin_rad_ = 0.0;
        breakaway_direction_ = 0;
        breakaway_active_ = false;
        breakaway_stationary_elapsed_s_ = 0.0;
        reference_initialized_ = false;
        aborted_ = false;
        phase_ = ArmExcitationPhase::outbound;
    }

    // Capture the initial arm position, evaluate the smooth reference, and
    // apply bounded PD feedback. The outer runtime still owns final limiting,
    // sensor fault latching, backend application, and motor authorization.
    Action step(const EstimatedState& state, const double dt_s) noexcept override
    {
        if (!config_valid_ || !valid_position_input(state, dt_s)) {
            abort();
            return safe_action();
        }
        if (aborted_) {
            return safe_action();
        }
        if (!reference_initialized_) {
            reference_rad_ = state.arm_position_rad;
            target_position_rad_ = reference_rad_;
            reference_initialized_ = true;
            // A finite-difference estimator cannot supply velocity on its first
            // sample. Capture zero in STANDBY; do not begin trajectory time.
            return safe_action();
        }
        if (!has_validity(state.validity, Validity::arm_velocity) ||
            !std::isfinite(state.arm_velocity_rad_s)) {
            abort();
            return safe_action();
        }

        update_target(elapsed_s_);
        const double position_error =
            target_position_rad_ - state.arm_position_rad;
        if (std::abs(position_error) > config_.maximum_position_error_rad ||
            std::abs(state.arm_velocity_rad_s) >
                config_.maximum_arm_velocity_rad_s) {
            abort();
            return safe_action();
        }
        const double velocity_error =
            target_velocity_rad_s_ - state.arm_velocity_rad_s;
        const double position_request =
            config_.position_gain_duty_per_rad * position_error;
        const double velocity_request =
            config_.velocity_gain_duty_per_rad_s * velocity_error;
        double requested = position_request + velocity_request;
        update_breakaway_state(state.arm_position_rad, state.arm_velocity_rad_s,
                               position_error, dt_s);
        if (breakaway_active_) {
            // Before measured travel proves breakaway, model-predicted
            // velocity is not evidence that the physical arm is moving. Do
            // not let that prediction cancel static-friction authority. Full
            // PD damping resumes immediately after the travel threshold.
            requested = position_request +
                        (breakaway_direction_ > 0
                             ? config_.positive_breakaway_duty
                             : -config_.negative_breakaway_duty);
        }
        requested = std::clamp(requested, -config_.maximum_duty,
                               config_.maximum_duty);
        const double maximum_change =
            config_.maximum_duty_rate_per_s * dt_s;
        const double duty =
            std::clamp(requested, previous_duty_ - maximum_change,
                       previous_duty_ + maximum_change);
        previous_duty_ = duty;
        elapsed_s_ += dt_s;

        Action action {};
        action.bridge_mode = BridgeMode::drive;
        action.duty = duty;
        return action;
    }

    /// Return the current trajectory/hold phase without changing controller state.
    ArmExcitationPhase phase() const noexcept { return phase_; }
    /// Return whether an invalid input or tracking bound latched safe output.
    bool aborted() const noexcept { return aborted_; }
    /// Return the captured arm position to which the trajectory returns.
    double reference_rad() const noexcept { return reference_rad_; }
    /// Return the position reference used during the most recent valid step.
    double target_position_rad() const noexcept { return target_position_rad_; }
    /// Return the velocity reference used during the most recent valid step.
    double target_velocity_rad_s() const noexcept
    {
        return target_velocity_rad_s_;
    }
    /// Return trajectory time accumulated only after estimator priming.
    double elapsed_s() const noexcept { return elapsed_s_; }
    /// Report whether the short static-friction boost is currently requested.
    bool breakaway_active() const noexcept { return breakaway_active_; }

private:
    /// Quintic interpolation with zero endpoint velocity and acceleration.
    static double minimum_jerk_position(const double fraction) noexcept
    {
        const double s = std::clamp(fraction, 0.0, 1.0);
        return s * s * s * (10.0 + s * (-15.0 + 6.0 * s));
    }

    /// Time derivative of the unit minimum-jerk position polynomial.
    static double minimum_jerk_velocity(const double fraction) noexcept
    {
        const double s = std::clamp(fraction, 0.0, 1.0);
        return 30.0 * s * s * (1.0 - s) * (1.0 - s);
    }

    /// Calculate the reference for outbound, return, or stationary hold.
    void update_target(const double elapsed_s) noexcept
    {
        if (elapsed_s < config_.outbound_duration_s) {
            phase_ = ArmExcitationPhase::outbound;
            const double fraction = elapsed_s / config_.outbound_duration_s;
            target_position_rad_ =
                reference_rad_ +
                config_.excursion_rad * minimum_jerk_position(fraction);
            target_velocity_rad_s_ =
                config_.excursion_rad * minimum_jerk_velocity(fraction) /
                config_.outbound_duration_s;
            return;
        }
        const double return_elapsed =
            elapsed_s - config_.outbound_duration_s;
        if (return_elapsed < config_.return_duration_s) {
            phase_ = ArmExcitationPhase::returning;
            const double fraction =
                return_elapsed / config_.return_duration_s;
            target_position_rad_ =
                reference_rad_ +
                config_.excursion_rad *
                    (1.0 - minimum_jerk_position(fraction));
            target_velocity_rad_s_ =
                -config_.excursion_rad * minimum_jerk_velocity(fraction) /
                config_.return_duration_s;
            return;
        }
        phase_ = ArmExcitationPhase::holding;
        target_position_rad_ = reference_rad_;
        target_velocity_rad_s_ = 0.0;
    }

    /// Arm a directional boost on a new motion request and release it after
    /// measured encoder travel. Returning to the quiet band clears direction
    /// memory, so a later correction can receive a fresh bounded boost.
    void update_breakaway_state(const double arm_position_rad,
                                const double arm_velocity_rad_s,
                                const double position_error,
                                const double dt_s) noexcept
    {
        const bool motion_requested =
            std::abs(position_error) >
            config_.breakaway_activation_error_rad;
        if (!motion_requested) {
            breakaway_active_ = false;
            breakaway_direction_ = 0;
            breakaway_origin_rad_ = arm_position_rad;
            breakaway_stationary_elapsed_s_ = 0.0;
            return;
        }

        // Static friction must be overcome toward the unresolved position
        // error. Model-predicted velocity can temporarily make the combined
        // PD request point backward while the encoder is still stationary;
        // using that sign would chatter the boost below physical breakaway.
        const int requested_direction = position_error > 0.0 ? 1 : -1;
        const double directional_boost =
            requested_direction > 0 ? config_.positive_breakaway_duty
                                    : config_.negative_breakaway_duty;
        if (directional_boost == 0.0) {
            breakaway_active_ = false;
            breakaway_direction_ = 0;
            breakaway_stationary_elapsed_s_ = 0.0;
            return;
        }
        if (requested_direction != breakaway_direction_) {
            breakaway_direction_ = requested_direction;
            breakaway_origin_rad_ = arm_position_rad;
            breakaway_active_ = true;
            breakaway_stationary_elapsed_s_ = 0.0;
        }
        if (breakaway_active_ &&
            std::abs(arm_position_rad - breakaway_origin_rad_) >=
                config_.breakaway_release_motion_rad) {
            breakaway_active_ = false;
            breakaway_stationary_elapsed_s_ = 0.0;
            return;
        }
        if (!breakaway_active_) {
            if (std::abs(arm_velocity_rad_s) <=
                config_.breakaway_stationary_velocity_rad_s) {
                breakaway_stationary_elapsed_s_ += dt_s;
            } else {
                breakaway_stationary_elapsed_s_ = 0.0;
            }
            if (breakaway_stationary_elapsed_s_ >=
                config_.breakaway_rearm_stationary_s) {
                breakaway_origin_rad_ = arm_position_rad;
                breakaway_active_ = true;
                breakaway_stationary_elapsed_s_ = 0.0;
            }
        }
    }

    /// Reject malformed tuning by removing all controller authority.
    static bool valid_config(const ArmPositionExcitationConfig& config) noexcept
    {
        return positive(config.sample_period_s) &&
               std::isfinite(config.excursion_rad) &&
               positive(config.outbound_duration_s) &&
               positive(config.return_duration_s) &&
               positive(config.position_gain_duty_per_rad) &&
               config.velocity_gain_duty_per_rad_s >= 0.0 &&
               std::isfinite(config.velocity_gain_duty_per_rad_s) &&
               config.positive_breakaway_duty >= 0.0 &&
               config.negative_breakaway_duty >= 0.0 &&
               config.positive_breakaway_duty <= config.maximum_duty &&
               config.negative_breakaway_duty <= config.maximum_duty &&
               config.breakaway_activation_error_rad >= 0.0 &&
               positive(config.breakaway_release_motion_rad) &&
               positive(config.breakaway_rearm_stationary_s) &&
               positive(config.breakaway_stationary_velocity_rad_s) &&
               std::isfinite(config.positive_breakaway_duty) &&
               std::isfinite(config.negative_breakaway_duty) &&
               std::isfinite(config.breakaway_activation_error_rad) &&
               std::isfinite(config.breakaway_release_motion_rad) &&
               positive(config.maximum_duty) && config.maximum_duty <= 1.0 &&
               positive(config.maximum_duty_rate_per_s) &&
               positive(config.maximum_position_error_rad) &&
               positive(config.maximum_arm_velocity_rad_s);
    }

    /// Require exact timing and position; velocity is required after priming.
    bool valid_position_input(const EstimatedState& state,
                              const double dt_s) const noexcept
    {
        return std::isfinite(dt_s) &&
               std::abs(dt_s - config_.sample_period_s) <= 1.0e-12 &&
               has_validity(state.validity, Validity::arm_position) &&
               std::isfinite(state.arm_position_rad);
    }

    /// Return whether a scalar is finite and strictly positive.
    static bool positive(const double value) noexcept
    {
        return std::isfinite(value) && value > 0.0;
    }

    /// Latch the no-authority phase and erase stored duty memory.
    void abort() noexcept
    {
        aborted_ = true;
        phase_ = ArmExcitationPhase::aborted;
        previous_duty_ = 0.0;
        breakaway_active_ = false;
        breakaway_direction_ = 0;
        breakaway_stationary_elapsed_s_ = 0.0;
        target_velocity_rad_s_ = 0.0;
    }

    ArmPositionExcitationConfig config_ {};
    double reference_rad_ = 0.0;
    double target_position_rad_ = 0.0;
    double target_velocity_rad_s_ = 0.0;
    double elapsed_s_ = 0.0;
    double previous_duty_ = 0.0;
    double breakaway_origin_rad_ = 0.0;
    double breakaway_stationary_elapsed_s_ = 0.0;
    int breakaway_direction_ = 0;
    bool config_valid_ = false;
    bool reference_initialized_ = false;
    bool aborted_ = false;
    bool breakaway_active_ = false;
    ArmExcitationPhase phase_ = ArmExcitationPhase::outbound;
};

} // namespace pidpendulum
