#include <pidpendulum/scheduling.hpp>

#include <cassert>
#include <cstddef>

namespace {

using namespace pidpendulum;

/// Clock double whose wake time and interruption status are test-controlled.
class FakeClock final : public MonotonicClock {
public:
    /// Return the configured monotonic instant without wall-clock access.
    std::int64_t now_ns() noexcept override { return now; }

    /// Record the requested deadline and move to the configured wake instant.
    ClockWaitStatus sleep_until_ns(const std::int64_t deadline_ns) noexcept override
    {
        last_deadline = deadline_ns;
        if (wait_status == ClockWaitStatus::released) {
            now = configured_wake_time >= 0 ? configured_wake_time : deadline_ns;
        }
        return wait_status;
    }

    std::int64_t now = 0;
    std::int64_t configured_wake_time = -1;
    std::int64_t last_deadline = 0;
    ClockWaitStatus wait_status = ClockWaitStatus::released;
};

/// Minimal backend double providing one timestamped sample and recording output.
class TimingBackend final : public Backend {
public:
    /// Advertise only the motor facility needed by this isolated composition.
    Capability capabilities() const noexcept override
    {
        return Capability::motor;
    }

    /// Return a monotonically sequenced sample at the configured acquisition time.
    RawSample acquire() noexcept override
    {
        RawSample sample {};
        sample.sequence = ++sequence;
        sample.timestamp_ns = acquisition_time_ns;
        return sample;
    }

    /// Record the final command; the deterministic backend always accepts it.
    bool apply(const Action& action) noexcept override
    {
        applied = action;
        return true;
    }

    std::uint64_t sequence = 0;
    std::int64_t acquisition_time_ns = 0;
    Action applied {};
};

/// Estimator double returning fully valid zero state for safety admission.
class TimingEstimator final : public Estimator {
public:
    /// This stateless estimator has no history to clear between runs.
    void reset() noexcept override { }

    /// Copy sample identity while declaring all required zero-state fields valid.
    EstimatedState update(const RawSample& sample, double) noexcept override
    {
        EstimatedState state {};
        state.sequence = sample.sequence;
        state.timestamp_ns = sample.timestamp_ns;
        state.validity = Validity::arm_position | Validity::pendulum_position |
                         Validity::arm_velocity | Validity::pendulum_velocity;
        return state;
    }
};

/// Controller double requesting a fixed low-authority DRIVE action.
class TimingController final : public Controller {
public:
    /// Fixed intent has no internal state to reset.
    void reset() noexcept override { }

    /// Return constant intent so timing tests isolate scheduling and lease logic.
    Action step(const EstimatedState&, double) noexcept override
    {
        Action action {};
        action.bridge_mode = BridgeMode::drive;
        action.duty = 0.1;
        return action;
    }
};

// Absolute phase must advance from scheduled deadlines rather than wake times,
// preventing accumulated drift when every release has small positive lateness.
void test_scheduler_uses_absolute_deadlines_without_drift()
{
    FakeClock clock;
    clock.now = 100;
    AbsolutePeriodicScheduler scheduler(10);
    assert(scheduler.start(clock));
    clock.configured_wake_time = 113;
    SchedulerRelease first = scheduler.wait_next(clock);
    assert(first.release_time_ns == 110);
    assert(first.lateness_ns == 3);
    assert(first.skipped_periods == 0);
    clock.configured_wake_time = 122;
    SchedulerRelease second = scheduler.wait_next(clock);
    assert(second.release_time_ns == 120);
    assert(clock.last_deadline == 120);
}

// Whole late periods are reported and removed from the future schedule so the
// controller never executes a burst of stale catch-up iterations.
void test_scheduler_skips_whole_missed_periods()
{
    FakeClock clock;
    AbsolutePeriodicScheduler scheduler(10);
    assert(scheduler.start(clock));
    clock.configured_wake_time = 37;
    const SchedulerRelease late = scheduler.wait_next(clock);
    assert(late.release_time_ns == 10);
    assert(late.lateness_ns == 27);
    assert(late.skipped_periods == 2);
    clock.configured_wake_time = 41;
    assert(scheduler.wait_next(clock).release_time_ns == 40);
}

// Interrupted waits must preserve the pending deadline so a signal-aware daemon
// may shut down or retry without silently losing a control release.
void test_interrupted_wait_does_not_advance_schedule()
{
    FakeClock clock;
    AbsolutePeriodicScheduler scheduler(10);
    assert(scheduler.start(clock));
    clock.wait_status = ClockWaitStatus::interrupted;
    assert(scheduler.wait_next(clock).status == ClockWaitStatus::interrupted);
    clock.wait_status = ClockWaitStatus::released;
    clock.configured_wake_time = 10;
    assert(scheduler.wait_next(clock).release_time_ns == 10);
}

// Lease generations and renewal sequences prevent delayed IPC messages from
// reviving expired authority or an experiment that has already been superseded.
void test_lease_rejects_expired_replayed_and_prior_generation_renewals()
{
    SupervisorLease lease(500);
    assert(lease.start(1, 100));
    assert(lease.valid(599));
    assert(!lease.valid(600));
    assert(!lease.renew(1, 1, 600));
    assert(!lease.start(1, 700));
    assert(lease.start(2, 700));
    assert(lease.renew(2, 1, 800));
    assert(!lease.renew(2, 1, 850));
    assert(!lease.renew(1, 2, 850));
    assert(lease.expiry_time_ns() == 1300);
    lease.revoke();
    assert(!lease.valid(900));
    assert(!lease.renew(2, 2, 900));
}

// Invalid durations, generations, times, and overflow must fail closed rather
// than producing an accidentally long-lived authorization interval.
void test_lease_rejects_invalid_and_overflowing_inputs()
{
    SupervisorLease disabled(0);
    assert(!disabled.start(1, 0));
    SupervisorLease lease(500);
    assert(!lease.start(0, 0));
    assert(!lease.start(1, -1));
    assert(!lease.start(1, std::numeric_limits<std::int64_t>::max() - 499));
}

// Scheduled composition must combine release metrics, backend acquisition time,
// execution duration, and requested/applied actions in canonical telemetry.
void test_scheduled_runtime_populates_timing_telemetry()
{
    FakeClock clock;
    clock.now = 1'140;
    TimingBackend backend;
    backend.acquisition_time_ns = 1'120;
    TimingEstimator estimator;
    TimingController controller;
    StateSafetySupervisor safety;
    DutyOutputLimiter limiter(OutputLimits {0.2, 1000.0});
    ModeManager mode;
    assert(mode.complete_boot(true));
    RuntimeEngine engine(backend, estimator, controller, safety, limiter, mode);
    assert(engine.reset_while_disarmed());
    assert(mode.arm_manual(true));
    SupervisorLease lease(500);
    assert(lease.start(1, 700));
    ScheduledRuntime runtime(engine, clock, lease, 50);
    SchedulerRelease release {};
    release.status = ClockWaitStatus::released;
    release.release_time_ns = 1'000;
    release.wake_time_ns = 1'100;
    release.lateness_ns = 100;
    release.skipped_periods = 2;

    const ScheduledRuntimeResult result =
        runtime.execute(release, RuntimeHealth {}, 0.005);
    assert(result.timing.sequence == 1);
    assert(result.timing.release_time_ns == 1'000);
    assert(result.timing.acquisition_time_ns == 1'120);
    assert(result.timing.execution_time_ns == 40);
    assert(result.timing.lateness_ns == 100);
    assert(result.timing.skipped_periods == 2);
    // Lateness beyond tolerance is a fault, so requested DRIVE is preserved for
    // diagnosis while the applied action proves lifecycle authorization was removed.
    assert(result.timing.requested_action.bridge_mode == BridgeMode::drive);
    assert(result.timing.applied_action.bridge_mode == BridgeMode::standby);
    assert(has_fault(result.runtime.latched_faults, Fault::deadline_missed));
}

// An expired lease must become the shared supervisor fault at the first release
// on or beyond expiry and must never allow the controller request to reach I/O.
void test_scheduled_runtime_converts_lease_expiry_to_safe_fault()
{
    FakeClock clock;
    clock.now = 1'000;
    TimingBackend backend;
    TimingEstimator estimator;
    TimingController controller;
    StateSafetySupervisor safety;
    DutyOutputLimiter limiter(OutputLimits {0.2, 1000.0});
    ModeManager mode;
    assert(mode.complete_boot(true));
    RuntimeEngine engine(backend, estimator, controller, safety, limiter, mode);
    assert(engine.reset_while_disarmed());
    assert(mode.arm_manual(true));
    SupervisorLease lease(500);
    assert(lease.start(1, 500));
    ScheduledRuntime runtime(engine, clock, lease, 1'000);
    SchedulerRelease release {};
    release.status = ClockWaitStatus::released;
    release.release_time_ns = 1'000;
    release.wake_time_ns = 1'000;

    const ScheduledRuntimeResult result =
        runtime.execute(release, RuntimeHealth {}, 0.005);
    assert(result.timing.applied_action.bridge_mode == BridgeMode::standby);
    assert(has_fault(result.runtime.latched_faults, Fault::supervisor_expired));
}

} // namespace

// Run dependency-free timing tests identically on Mac and ARMv7 Linux.
int main()
{
    test_scheduler_uses_absolute_deadlines_without_drift();
    test_scheduler_skips_whole_missed_periods();
    test_interrupted_wait_does_not_advance_schedule();
    test_lease_rejects_expired_replayed_and_prior_generation_renewals();
    test_lease_rejects_invalid_and_overflowing_inputs();
    test_scheduled_runtime_populates_timing_telemetry();
    test_scheduled_runtime_converts_lease_expiry_to_safe_fault();
    return 0;
}
