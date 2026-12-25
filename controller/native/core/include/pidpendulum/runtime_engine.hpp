#pragma once

// Deterministic composition of the native control pipeline.
//
// The engine deliberately owns no clock, scheduler, IPC endpoint, logger, or
// hardware object lifetime. A future daemon supplies one health snapshot and
// positive sample interval per release. Keeping those concerns outside makes
// the safety/action order exactly reproducible in host and ARM-native tests.

#include <pidpendulum/runtime.hpp>

namespace pidpendulum {

/// Runtime conditions observed outside the pure control components.
struct RuntimeHealth {
    // True when the scheduler or sample-age policy declares this observation
    // stale. The clock owner computes age; the engine only handles the result.
    bool sample_stale = false;
    // True when release/execution timing exceeded the experiment's deadline.
    bool deadline_missed = false;
    // False when the supervising process has not renewed its bounded lease.
    bool supervisor_lease_valid = true;
    // A signal or explicit command requests irreversible process shutdown.
    bool shutdown_requested = false;
};

/// Complete deterministic outcome of one native runtime release.
struct RuntimeStepResult {
    RawSample raw_sample {};
    EstimatedState estimated_state {};
    Action requested_action {};
    Action authorized_action {};
    Action permitted_action {};
    // Action passed to the first Backend::apply attempt after final limiting.
    Action attempted_action {};
    // Best-known physical intent after fallback. If fallback fails this remains
    // the safe command that was attempted, not proof that hardware established it.
    Action applied_action {};
    Fault latched_faults = Fault::none;
    bool primary_apply_succeeded = false;
    bool safe_fallback_attempted = false;
    bool safe_fallback_succeeded = false;
};

/// Execute the fixed control/safety/backend pipeline without owning scheduling.
class RuntimeEngine {
public:
    // All collaborators outlive the engine. Reference ownership avoids hidden
    // allocation and makes the exact selected implementations explicit.
    RuntimeEngine(Backend& backend, Estimator& estimator, Controller& controller,
                  SafetySupervisor& safety, OutputLimiter& limiter,
                  ModeManager& mode_manager) noexcept
        : backend_(backend), estimator_(estimator), controller_(controller),
          safety_(safety), limiter_(limiter), mode_manager_(mode_manager)
    {
    }

    // Reset stateful control components only while DISARMED. Lifecycle faults
    // must be cleared explicitly through ModeManager before this can succeed.
    bool reset_while_disarmed() noexcept
    {
        if (mode_manager_.state() != RuntimeState::disarmed ||
            mode_manager_.latched_faults() != Fault::none) {
            return false;
        }
        estimator_.reset();
        controller_.reset();
        safety_.reset();
        limiter_.reset();
        return true;
    }

    // Run one release. Armed releases use the documented acquire-to-apply
    // pipeline. Every non-armed state bypasses estimation/control and commands
    // STANDBY, preventing diagnostic loops from accidentally producing torque.
    RuntimeStepResult step(const RuntimeHealth& health, const double dt_s) noexcept
    {
        if (health.shutdown_requested) {
            mode_manager_.begin_shutdown();
        }
        if (!mode_manager_.motor_output_permitted()) {
            return apply_safe_action();
        }
        if (!std::isfinite(dt_s) || dt_s <= 0.0) {
            // Estimators and controllers require a positive interval. Treat a
            // scheduler supplying anything else as a missed deadline rather
            // than invoking control code with undefined timing semantics.
            mode_manager_.enter_fault(Fault::deadline_missed);
            return apply_safe_action();
        }

        RuntimeStepResult result {};
        result.raw_sample = backend_.acquire();
        limiter_.observe_raw_sample(result.raw_sample);
        result.estimated_state = estimator_.update(result.raw_sample, dt_s);
        result.requested_action = controller_.step(result.estimated_state, dt_s);

        // Runtime and acquisition faults revoke lifecycle authority before the
        // controller request can propagate. Safety filtering still runs below
        // so its independent latch observes invalid state and upstream faults.
        latch_external_faults(health, result.raw_sample, result.estimated_state);
        result.authorized_action = mode_manager_.authorize(result.requested_action);
        result.permitted_action =
            safety_.filter(result.estimated_state, result.authorized_action);
        if (safety_.latched_faults() != Fault::none) {
            mode_manager_.enter_fault(safety_.latched_faults());
        }
        result.attempted_action = limiter_.apply_limits(result.permitted_action, dt_s);
        result.applied_action = result.attempted_action;
        result.primary_apply_succeeded = backend_.apply(result.attempted_action);
        if (result.primary_apply_succeeded) {
            estimator_.observe_applied_action(result.applied_action);
        }

        if (!result.primary_apply_succeeded) {
            // A failed apply means the physical state is unknown. Revoke
            // authority, reset limiter history, and make one bounded attempt to
            // establish STANDBY. Independent hardware disable remains required
            // because software cannot guarantee that this fallback succeeds.
            mode_manager_.enter_fault(Fault::backend_error);
            limiter_.reset();
            result.safe_fallback_attempted = true;
            result.applied_action = safe_action();
            result.safe_fallback_succeeded = backend_.apply(result.applied_action);
            if (result.safe_fallback_succeeded) {
                estimator_.observe_applied_action(result.applied_action);
            }
        }
        result.latched_faults = combined_faults();
        return result;
    }

private:
    /// Combine lifecycle and safety latches for one telemetry-friendly value.
    Fault combined_faults() const noexcept
    {
        return mode_manager_.latched_faults() | safety_.latched_faults();
    }

    // Convert external health and data faults into the shared fault vocabulary.
    // Multiple simultaneous causes are retained for post-run diagnosis.
    void latch_external_faults(const RuntimeHealth& health,
                               const RawSample& raw,
                               const EstimatedState& state) noexcept
    {
        if (health.sample_stale) {
            mode_manager_.enter_fault(Fault::stale_sample);
        }
        if (health.deadline_missed) {
            mode_manager_.enter_fault(Fault::deadline_missed);
        }
        if (!health.supervisor_lease_valid) {
            mode_manager_.enter_fault(Fault::supervisor_expired);
        }
        if (raw.faults != Fault::none) {
            mode_manager_.enter_fault(raw.faults);
        }
        if (state.faults != Fault::none) {
            mode_manager_.enter_fault(state.faults);
        }
    }

    // Command STANDBY outside armed operation. A failed safe apply is still
    // latched as a backend fault, because repeated software calls cannot prove
    // that an unresponsive output device is de-energized.
    RuntimeStepResult apply_safe_action() noexcept
    {
        RuntimeStepResult result {};
        limiter_.reset();
        result.attempted_action = safe_action();
        result.applied_action = result.attempted_action;
        result.primary_apply_succeeded = backend_.apply(result.attempted_action);
        if (result.primary_apply_succeeded) {
            estimator_.observe_applied_action(result.applied_action);
        }
        if (!result.primary_apply_succeeded) {
            mode_manager_.enter_fault(Fault::backend_error);
        }
        result.latched_faults = combined_faults();
        return result;
    }

    Backend& backend_;
    Estimator& estimator_;
    Controller& controller_;
    SafetySupervisor& safety_;
    OutputLimiter& limiter_;
    ModeManager& mode_manager_;
};

} // namespace pidpendulum
