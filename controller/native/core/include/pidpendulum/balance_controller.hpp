#pragma once

// Allocation-free discrete upright observer and LQR controller.
//
// Matrices are designed and versioned by host-side Python tools, then copied
// into this fixed-size configuration before a run. The 200 Hz step path owns no
// clocks, hardware, logging, exceptions, or dynamic storage. It consumes only
// measured arm/pendulum positions; velocity fields in EstimatedState are
// deliberately ignored because the observer estimates both rates.

#include <pidpendulum/runtime.hpp>

#include <array>
#include <cmath>
#include <cstddef>

namespace pidpendulum {

/// Fixed matrices, timing, authority, and local-region limits for one design.
struct ObserverLqrBalanceConfig {
    // Row-major matrices use the canonical state order: arm error, upright
    // error, arm rate, and pendulum rate. Observer measurements are the two
    // position errors in that order.
    // Exact-ZOH state transition over sample_period_s, dimensionless mapping.
    std::array<double, 16> discrete_a {};
    // State change per held average motor-terminal volt over one sample.
    std::array<double, 4> discrete_b_voltage {};
    // Observer correction from arm/pendulum position innovations to all states.
    std::array<double, 8> correction_gain {};
    // LQR motor-voltage gain per canonical state unit.
    std::array<double, 4> gain_voltage {};
    // Required fixed control interval; a mismatch latches a safe abort.
    double sample_period_s = 0.005;
    // Motor-bus volts used to convert requested average voltage into duty.
    double bus_voltage_v = 7.4;
    // Maximum absolute signed duty before the controller-local slew limit.
    double maximum_duty = 0.4;
    // Maximum absolute signed-duty change per second.
    double maximum_duty_rate_per_s = 20.0;
    // Absolute measured upright error that leaves the local balance region.
    double exit_upright_error_rad = 0.4363323129985824;
    // Absolute estimated arm speed that latches a safe abort.
    double maximum_arm_velocity_rad_s = 15.0;
    // Absolute estimated pendulum speed that latches a safe abort.
    double maximum_pendulum_velocity_rad_s = 15.0;
};

/// Run the deployable position observer, LQR feedback, and local output limits.
class ObserverLqrBalanceController final : public Controller {
public:
    /// Copy and validate immutable design data outside the real-time step path.
    explicit ObserverLqrBalanceController(
        const ObserverLqrBalanceConfig& config) noexcept
        : config_(config), config_valid_(valid_config(config))
    {
        reset();
    }

    /// Clear capture reference, estimate, prior command, and abort latch.
    void reset() noexcept override
    {
        arm_reference_rad_ = 0.0;
        estimate_.fill(0.0);
        previous_voltage_v_ = 0.0;
        previous_duty_ = 0.0;
        requested_voltage_v_ = 0.0;
        reference_initialized_ = false;
        estimate_initialized_ = false;
        aborted_ = false;
    }

    /// Predict/correct state and return one bounded signed-duty request.
    Action step(const EstimatedState& state, const double dt_s) noexcept override
    {
        if (!config_valid_ || !std::isfinite(dt_s) ||
            std::abs(dt_s - config_.sample_period_s) > 1e-12 ||
            !has_validity(state.validity, Validity::arm_position) ||
            !has_validity(state.validity, Validity::pendulum_position) ||
            !std::isfinite(state.arm_position_rad) ||
            !std::isfinite(state.pendulum_position_rad)) {
            abort();
            return safe_action();
        }
        if (aborted_) {
            return safe_action();
        }
        if (!reference_initialized_) {
            arm_reference_rad_ = state.arm_position_rad;
            reference_initialized_ = true;
        }
        const std::array<double, 2> measurement {
            wrapped_error(state.arm_position_rad, arm_reference_rad_),
            wrapped_error(state.pendulum_position_rad, pi),
        };
        if (std::abs(measurement[1]) >= config_.exit_upright_error_rad) {
            abort();
            return safe_action();
        }
        if (!estimate_initialized_) {
            estimate_ = {measurement[0], measurement[1], 0.0, 0.0};
            estimate_initialized_ = true;
        } else {
            std::array<double, 4> predicted {};
            for (std::size_t row = 0; row < 4; ++row) {
                double value = config_.discrete_b_voltage[row] *
                               previous_voltage_v_;
                for (std::size_t column = 0; column < 4; ++column) {
                    value += config_.discrete_a[row * 4 + column] *
                             estimate_[column];
                }
                predicted[row] = value;
            }
            const std::array<double, 2> innovation {
                wrapped_error(measurement[0], predicted[0]),
                wrapped_error(measurement[1], predicted[1]),
            };
            for (std::size_t row = 0; row < 4; ++row) {
                estimate_[row] = predicted[row] +
                                 config_.correction_gain[row * 2] * innovation[0] +
                                 config_.correction_gain[row * 2 + 1] * innovation[1];
            }
        }
        if (!finite(estimate_) ||
            std::abs(estimate_[2]) >= config_.maximum_arm_velocity_rad_s ||
            std::abs(estimate_[3]) >=
                config_.maximum_pendulum_velocity_rad_s) {
            abort();
            return safe_action();
        }
        requested_voltage_v_ = 0.0;
        for (std::size_t index = 0; index < 4; ++index) {
            requested_voltage_v_ -=
                config_.gain_voltage[index] * estimate_[index];
        }
        double requested_duty = requested_voltage_v_ / config_.bus_voltage_v;
        requested_duty = std::clamp(requested_duty, -config_.maximum_duty,
                                    config_.maximum_duty);
        const double maximum_change =
            config_.maximum_duty_rate_per_s * dt_s;
        const double duty =
            std::clamp(requested_duty, previous_duty_ - maximum_change,
                       previous_duty_ + maximum_change);
        previous_duty_ = duty;
        previous_voltage_v_ = duty * config_.bus_voltage_v;
        Action action {};
        action.bridge_mode = BridgeMode::drive;
        action.duty = duty;
        return action;
    }

    /// Return whether invalid input or a local-region limit latched STANDBY.
    bool aborted() const noexcept { return aborted_; }
    /// Return the unconstrained voltage request from the most recent valid step.
    double requested_voltage_v() const noexcept { return requested_voltage_v_; }
    /// Return the canonical observer error state for telemetry and parity tests.
    const std::array<double, 4>& estimated_state() const noexcept
    {
        return estimate_;
    }
    /// Report whether estimated_state contains an initialized observation.
    bool estimate_initialized() const noexcept { return estimate_initialized_; }

private:
    static constexpr double pi = 3.141592653589793238462643383279502884;

    /// Return the shortest signed angular displacement from a reference.
    static double wrapped_error(const double value,
                                const double reference) noexcept
    {
        return std::atan2(std::sin(value - reference),
                          std::cos(value - reference));
    }

    /// Validate every immutable scalar and matrix before allowing authority.
    static bool valid_config(const ObserverLqrBalanceConfig& config) noexcept
    {
        return finite(config.discrete_a) && finite(config.discrete_b_voltage) &&
               finite(config.correction_gain) && finite(config.gain_voltage) &&
               positive(config.sample_period_s) && positive(config.bus_voltage_v) &&
               positive(config.maximum_duty) && config.maximum_duty <= 1.0 &&
               positive(config.maximum_duty_rate_per_s) &&
               positive(config.exit_upright_error_rad) &&
               config.exit_upright_error_rad < pi &&
               positive(config.maximum_arm_velocity_rad_s) &&
               positive(config.maximum_pendulum_velocity_rad_s);
    }

    template <std::size_t Size>
    /// Return whether every fixed-array element is finite.
    static bool finite(const std::array<double, Size>& values) noexcept
    {
        for (const double value : values) {
            if (!std::isfinite(value)) {
                return false;
            }
        }
        return true;
    }

    /// Return whether a scalar is finite and strictly positive.
    static bool positive(const double value) noexcept
    {
        return std::isfinite(value) && value > 0.0;
    }

    /// Latch safe state and erase command memory without erasing diagnostics.
    void abort() noexcept
    {
        aborted_ = true;
        previous_voltage_v_ = 0.0;
        previous_duty_ = 0.0;
    }

    ObserverLqrBalanceConfig config_ {};
    std::array<double, 4> estimate_ {};
    double arm_reference_rad_ = 0.0;
    double previous_voltage_v_ = 0.0;
    double previous_duty_ = 0.0;
    double requested_voltage_v_ = 0.0;
    bool config_valid_ = false;
    bool reference_initialized_ = false;
    bool estimate_initialized_ = false;
    bool aborted_ = false;
};

} // namespace pidpendulum
