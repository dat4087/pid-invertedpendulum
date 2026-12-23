#include <pidpendulum/runtime_engine.hpp>

#include <cassert>
#include <cstddef>

namespace {

using namespace pidpendulum;

constexpr Validity complete_validity =
    Validity::arm_position | Validity::pendulum_position |
    Validity::arm_velocity | Validity::pendulum_velocity;

/// Deterministic backend double that records bounded apply attempts.
class RecordingBackend final : public Backend {
public:
    /// Report the facilities needed by the isolated runtime tests.
    Capability capabilities() const noexcept override
    {
        return Capability::motor | Capability::arm_encoder |
               Capability::pendulum_adc;
    }

    /// Return the configured sample and count exactly one acquisition.
    RawSample acquire() noexcept override
    {
        ++acquire_count;
        return sample;
    }

    /// Record each command and consume the configured per-attempt result.
    bool apply(const Action& action) noexcept override
    {
        if (apply_count < recorded_actions_size) {
            recorded_actions[apply_count] = action;
        }
        const bool result = apply_count == 0 ? first_apply_result : fallback_result;
        ++apply_count;
        return result;
    }

    static constexpr std::size_t recorded_actions_size = 2;
    RawSample sample {};
    Action recorded_actions[recorded_actions_size] {};
    std::size_t acquire_count = 0;
    std::size_t apply_count = 0;
    bool first_apply_result = true;
    bool fallback_result = true;
};

/// Estimator double that exposes reset/update order without deriving state.
class FixedEstimator final : public Estimator {
public:
    /// Record reset so DISARMED reset behavior can be asserted.
    void reset() noexcept override { reset_called = true; }

    /// Return configured state while preserving the source sequence/timestamp.
    EstimatedState update(const RawSample& sample, const double) noexcept override
    {
        ++update_count;
        EstimatedState result = state;
        result.sequence = sample.sequence;
        result.timestamp_ns = sample.timestamp_ns;
        return result;
    }

    /// Record only actions the backend reports it actually established.
    void observe_applied_action(const Action& action) noexcept override
    {
        ++observed_action_count;
        last_observed_action = action;
    }

    EstimatedState state {};
    Action last_observed_action {};
    std::size_t update_count = 0;
    std::size_t observed_action_count = 0;
    bool reset_called = false;
};

/// Controller double producing one explicit request for pipeline assertions.
class FixedController final : public Controller {
public:
    /// Record reset and clear request to prove old intent cannot cross runs.
    void reset() noexcept override
    {
        reset_called = true;
        request = safe_action();
    }

    /// Return configured intent and count exactly one armed control evaluation.
    Action step(const EstimatedState&, const double) noexcept override
    {
        ++step_count;
        return request;
    }

    Action request {};
    std::size_t step_count = 0;
    bool reset_called = false;
};

/// Bundle test doubles with production core components and a conservative limit.
struct Fixture {
    Fixture()
        : limiter(OutputLimits {0.25, 1000.0}),
          engine(backend, estimator, controller, safety, limiter, mode)
    {
        estimator.state.validity = complete_validity;
        controller.request.bridge_mode = BridgeMode::drive;
        controller.request.duty = 0.2;
    }

    /// Complete boot and arm only after resetting every stateful component.
    void arm()
    {
        assert(mode.complete_boot(true));
        assert(engine.reset_while_disarmed());
        controller.request.bridge_mode = BridgeMode::drive;
        controller.request.duty = 0.2;
        assert(mode.arm_manual(true));
    }

    RecordingBackend backend;
    FixedEstimator estimator;
    FixedController controller;
    StateSafetySupervisor safety;
    DutyOutputLimiter limiter;
    ModeManager mode;
    RuntimeEngine engine;
};

// Protect the exact successful pipeline: one acquisition and controller step
// produce distinct requested/applied telemetry and one limited backend command.
void test_armed_step_runs_pipeline_and_records_intervention()
{
    Fixture fixture;
    fixture.arm();
    fixture.controller.request.duty = 0.8;
    const RuntimeStepResult result = fixture.engine.step(RuntimeHealth {}, 0.005);
    assert(fixture.backend.acquire_count == 1);
    assert(fixture.estimator.update_count == 1);
    assert(fixture.controller.step_count == 1);
    assert(result.requested_action.duty == 0.8);
    assert(result.applied_action.duty == 0.25);
    assert(result.primary_apply_succeeded);
    assert(!result.safe_fallback_attempted);
    assert(result.latched_faults == Fault::none);
    assert(fixture.estimator.observed_action_count == 1);
    assert(fixture.estimator.last_observed_action.bridge_mode == BridgeMode::drive);
    assert(fixture.estimator.last_observed_action.duty == 0.25);
}

// A scheduler or lease failure must revoke authority before application while
// retaining all simultaneous causes in telemetry for post-run diagnosis.
void test_runtime_health_faults_force_standby_and_latch_all_causes()
{
    Fixture fixture;
    fixture.arm();
    RuntimeHealth health {};
    health.sample_stale = true;
    health.deadline_missed = true;
    health.supervisor_lease_valid = false;
    const RuntimeStepResult result = fixture.engine.step(health, 0.005);
    assert(result.applied_action.bridge_mode == BridgeMode::standby);
    assert(has_fault(result.latched_faults, Fault::stale_sample));
    assert(has_fault(result.latched_faults, Fault::deadline_missed));
    assert(has_fault(result.latched_faults, Fault::supervisor_expired));
    assert(fixture.mode.state() == RuntimeState::fault);
}

// Invalid sensor state must be independently caught by the safety supervisor,
// even when external health and acquisition fault flags appear healthy.
void test_invalid_estimate_is_safed_and_latched()
{
    Fixture fixture;
    fixture.arm();
    fixture.estimator.state.validity = Validity::arm_position;
    const RuntimeStepResult result = fixture.engine.step(RuntimeHealth {}, 0.005);
    assert(result.applied_action.bridge_mode == BridgeMode::standby);
    assert(has_fault(result.latched_faults, Fault::sensor_invalid));
    assert(fixture.mode.state() == RuntimeState::fault);
}

// Backend rejection leaves physical output unknown, so the engine must latch a
// backend fault and make exactly one explicit STANDBY fallback attempt.
void test_backend_failure_attempts_safe_fallback()
{
    Fixture fixture;
    fixture.arm();
    fixture.backend.first_apply_result = false;
    fixture.backend.fallback_result = true;
    const RuntimeStepResult result = fixture.engine.step(RuntimeHealth {}, 0.005);
    assert(fixture.backend.apply_count == 2);
    assert(fixture.backend.recorded_actions[0].bridge_mode == BridgeMode::drive);
    assert(fixture.backend.recorded_actions[1].bridge_mode == BridgeMode::standby);
    assert(!result.primary_apply_succeeded);
    assert(result.safe_fallback_attempted);
    assert(result.safe_fallback_succeeded);
    assert(has_fault(result.latched_faults, Fault::backend_error));
    // The rejected DRIVE attempt must never become the estimator's assumed
    // input; only the successfully established STANDBY fallback is causal.
    assert(fixture.estimator.observed_action_count == 1);
    assert(fixture.estimator.last_observed_action.bridge_mode == BridgeMode::standby);
}

// DISARMED and shutdown releases must bypass acquisition and control entirely,
// command STANDBY, and never allow shutdown to transition back to an armed mode.
void test_nonarmed_step_bypasses_control_and_commands_standby()
{
    Fixture fixture;
    assert(fixture.mode.complete_boot(true));
    RuntimeStepResult result = fixture.engine.step(RuntimeHealth {}, 0.005);
    assert(fixture.backend.acquire_count == 0);
    assert(fixture.controller.step_count == 0);
    assert(result.applied_action.bridge_mode == BridgeMode::standby);

    RuntimeHealth shutdown {};
    shutdown.shutdown_requested = true;
    result = fixture.engine.step(shutdown, 0.005);
    assert(fixture.mode.state() == RuntimeState::shutdown);
    assert(result.applied_action.bridge_mode == BridgeMode::standby);
    assert(!fixture.mode.arm_manual(true));
}

// Reset is legal only in a clean DISARMED state and must reach every stateful
// collaborator before the next experiment can be armed.
void test_reset_is_restricted_to_clean_disarmed_state()
{
    Fixture fixture;
    assert(!fixture.engine.reset_while_disarmed());
    assert(fixture.mode.complete_boot(true));
    assert(fixture.engine.reset_while_disarmed());
    assert(fixture.estimator.reset_called);
    assert(fixture.controller.reset_called);
    assert(fixture.mode.arm_manual(true));
    assert(!fixture.engine.reset_while_disarmed());
}

// Invalid intervals must never reach estimation or control because derivative
// and slew calculations have no defined meaning at zero or negative elapsed time.
void test_invalid_interval_faults_before_control_evaluation()
{
    Fixture fixture;
    fixture.arm();
    const RuntimeStepResult result = fixture.engine.step(RuntimeHealth {}, 0.0);
    assert(fixture.backend.acquire_count == 0);
    assert(fixture.estimator.update_count == 0);
    assert(fixture.controller.step_count == 0);
    assert(result.applied_action.bridge_mode == BridgeMode::standby);
    assert(has_fault(result.latched_faults, Fault::deadline_missed));
}

} // namespace

// Run dependency-free tests on both the Mac and resource-constrained Blue.
int main()
{
    test_armed_step_runs_pipeline_and_records_intervention();
    test_runtime_health_faults_force_standby_and_latch_all_causes();
    test_invalid_estimate_is_safed_and_latched();
    test_backend_failure_attempts_safe_fallback();
    test_nonarmed_step_bypasses_control_and_commands_standby();
    test_reset_is_restricted_to_clean_disarmed_state();
    test_invalid_interval_faults_before_control_evaluation();
    return 0;
}
