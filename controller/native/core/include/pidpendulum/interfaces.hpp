#pragma once

// Narrow ownership boundaries for replaceable backends, estimators, and
// controllers. Concrete real-time implementations may use static dispatch,
// but must preserve these semantics and must not allocate in step methods.

#include <pidpendulum/contracts.hpp>

namespace pidpendulum {

/// Capabilities that must all exist before an experiment may be admitted.
struct ExperimentRequirements {
    // Union of every facility that must be available for the complete run.
    Capability required_capabilities = Capability::none;
};

/// Return whether every required capability bit is available.
constexpr bool supports_capabilities(const Capability available,
                                     const Capability required) noexcept
{
    return (static_cast<std::uint32_t>(available) &
            static_cast<std::uint32_t>(required)) ==
           static_cast<std::uint32_t>(required);
}

/// Admit an experiment only when its complete capability mask is supported.
constexpr bool admits_experiment(
    const Capability available,
    const ExperimentRequirements& requirements) noexcept
{
    return supports_capabilities(available,
                                 requirements.required_capabilities);
}

/// Own one physical or simulated I/O implementation and its failure boundary.
class Backend {
public:
    virtual ~Backend() = default;

    // Immutable after construction. Called before arming to reject experiments
    // whose required sensor, actuator, or watchdog facilities are unavailable.
    virtual Capability capabilities() const noexcept = 0;

    // Acquire exactly one observation. The control thread calls this once per
    // iteration before estimator update. It must not allocate, block on network
    // I/O, log, throw, or invent valid zeroes when a channel fails.
    virtual RawSample acquire() noexcept = 0;

    // Apply one already safety-filtered action and return false if the requested
    // physical state could not be established. Implementations must fail safe,
    // avoid allocation and unbounded blocking, and never throw.
    virtual bool apply(const Action& action) noexcept = 0;
};

/// Convert timestamped raw observations into controller-ready SI state.
class Estimator {
public:
    virtual ~Estimator() = default;
    // Clear all filter/history state. The runtime calls reset while disarmed,
    // before the first update of a run or after a discontinuous replay seek.
    virtual void reset() noexcept = 0;

    // Convert one RawSample to SI state. dt_s is the measured positive interval
    // represented by the sample, not an invitation to read a wall clock. Invalid
    // inputs remain invalid in the output unless a documented estimator can
    // support the estimate. The method must be bounded and allocation-free.
    virtual EstimatedState update(const RawSample& sample,
                                  double dt_s) noexcept = 0;

    // Observe the exact post-limiter action held until the next sample. Simple
    // sensor-only estimators need no actuator history and inherit this no-op;
    // model-based estimators override it for causal prediction.
    virtual void observe_applied_action(const Action& action) noexcept
    {
        (void)action;
    }
};

/// Produce actuator intent without owning hardware or final safety authority.
class Controller {
public:
    virtual ~Controller() = default;
    // Clear integrators, differentiators, mode-local memory, and prior outputs.
    // Called while output is safe before a new run or controller activation.
    virtual void reset() noexcept = 0;

    // Produce the requested action from state and a positive sample interval.
    // This method has no hardware, wall-clock, logging, socket, or allocation
    // access. The safety supervisor and output limiter run after it, so its
    // return value is requested intent rather than guaranteed applied output.
    virtual Action step(const EstimatedState& state, double dt_s) noexcept = 0;
};

/// Replace unsafe controller intent using state and runtime safety policy.
class SafetySupervisor {
public:
    virtual ~SafetySupervisor() = default;
    // Clear latched safety causes while disarmed; callers must never use reset
    // to recover automatically during an armed experiment.
    virtual void reset() noexcept = 0;

    /// Return every safety cause accumulated since the last disarmed reset.
    virtual Fault latched_faults() const noexcept = 0;

    // Replace unsafe intent with the configured state-dependent safe action.
    // This runs after the controller and before the output limiter/backend.
    virtual Action filter(const EstimatedState& state,
                          const Action& requested) noexcept = 0;
};

/// Enforce final numeric actuator limits immediately before backend apply.
class OutputLimiter {
public:
    virtual ~OutputLimiter() = default;
    // Clear output history while safe so later arming cannot restore stale
    // duty or bypass configured slew limits.
    virtual void reset() noexcept = 0;

    // Observe the same raw sample acquired for this release. Ordinary limiters
    // ignore it; voltage-aware limiters use only explicitly valid bus data.
    virtual void observe_raw_sample(const RawSample&) noexcept { }

    // Enforce numeric duty, slew, and model-based limits over positive dt_s.
    // The returned value is the only action eligible for Backend::apply().
    virtual Action apply_limits(const Action& permitted,
                                double dt_s) noexcept = 0;
};

} // namespace pidpendulum
