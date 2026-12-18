#pragma once

// Allocation-free scheduling and supervisor-lease primitives.
//
// The clock is injected so deadline, skip, expiry, and telemetry behavior can
// be tested without sleeping. POSIX clock access belongs in the platform
// adapter; this header contains only deterministic time arithmetic.

#include <pidpendulum/contracts.hpp>
#include <pidpendulum/runtime_engine.hpp>

#include <algorithm>
#include <cstdint>
#include <limits>

namespace pidpendulum {

/// Result of waiting for one absolute monotonic deadline.
enum class ClockWaitStatus : std::uint8_t {
    released = 0,
    interrupted = 1,
    error = 2,
};

/// Injectable monotonic time and absolute-wait boundary.
class MonotonicClock {
public:
    virtual ~MonotonicClock() = default;

    /// Return monotonic nanoseconds, or a negative value on clock failure.
    virtual std::int64_t now_ns() noexcept = 0;

    // Wait until an absolute monotonic deadline. Interrupted waits remain
    // distinguishable so the daemon can observe its signal flag before retrying.
    virtual ClockWaitStatus sleep_until_ns(std::int64_t deadline_ns) noexcept = 0;
};

/// Timing result for one release, including skipped periods but no catch-up work.
struct SchedulerRelease {
    ClockWaitStatus status = ClockWaitStatus::error;
    std::int64_t release_time_ns = 0;
    std::int64_t wake_time_ns = 0;
    std::int64_t lateness_ns = 0;
    std::uint64_t skipped_periods = 0;
};

/// Absolute periodic scheduler that skips stale releases instead of bursting.
class AbsolutePeriodicScheduler {
public:
    /// Store a positive period in nanoseconds; invalid periods fail on start.
    explicit AbsolutePeriodicScheduler(const std::int64_t period_ns) noexcept
        : period_ns_(period_ns)
    {
    }

    // Schedule the first release one complete period after the supplied clock
    // instant. This makes startup work occur before periodic timing begins.
    bool start(MonotonicClock& clock) noexcept
    {
        const std::int64_t now = clock.now_ns();
        if (period_ns_ <= 0 || now < 0 ||
            now > std::numeric_limits<std::int64_t>::max() - period_ns_) {
            started_ = false;
            return false;
        }
        next_release_ns_ = now + period_ns_;
        started_ = true;
        return true;
    }

    /// Forget the schedule; a later start establishes a new absolute phase.
    void reset() noexcept
    {
        started_ = false;
        next_release_ns_ = 0;
    }

    // Wait for one release. Whole late periods are counted and skipped by
    // advancing the next deadline; no stale catch-up iterations are emitted.
    SchedulerRelease wait_next(MonotonicClock& clock) noexcept
    {
        SchedulerRelease release {};
        if (!started_) {
            return release;
        }
        release.release_time_ns = next_release_ns_;
        release.status = clock.sleep_until_ns(next_release_ns_);
        if (release.status != ClockWaitStatus::released) {
            return release;
        }
        release.wake_time_ns = clock.now_ns();
        if (release.wake_time_ns < 0) {
            release.status = ClockWaitStatus::error;
            return release;
        }
        release.lateness_ns =
            std::max<std::int64_t>(0, release.wake_time_ns - next_release_ns_);
        release.skipped_periods = static_cast<std::uint64_t>(
            release.lateness_ns / period_ns_);
        const auto periods_to_advance = release.skipped_periods + 1U;
        if (periods_to_advance > static_cast<std::uint64_t>(
                                     std::numeric_limits<std::int64_t>::max() /
                                     period_ns_)) {
            release.status = ClockWaitStatus::error;
            started_ = false;
            return release;
        }
        const std::int64_t advance =
            static_cast<std::int64_t>(periods_to_advance) * period_ns_;
        if (next_release_ns_ >
            std::numeric_limits<std::int64_t>::max() - advance) {
            release.status = ClockWaitStatus::error;
            started_ = false;
            return release;
        }
        next_release_ns_ += advance;
        return release;
    }

    /// Return the configured interval in monotonic nanoseconds.
    std::int64_t period_ns() const noexcept { return period_ns_; }

private:
    std::int64_t period_ns_ = 0;
    std::int64_t next_release_ns_ = 0;
    bool started_ = false;
};

/// Renewable, generation-scoped authority measured only on a monotonic clock.
class SupervisorLease {
public:
    /// Store the proposed lease duration; nonpositive values grant no authority.
    explicit SupervisorLease(const std::int64_t duration_ns) noexcept
        : duration_ns_(duration_ns)
    {
    }

    // Start a strictly newer experiment generation. Generation zero is
    // reserved as invalid so value-initialized or replayed messages cannot arm.
    bool start(const std::uint64_t generation,
               const std::int64_t receipt_time_ns) noexcept
    {
        if (duration_ns_ <= 0 || generation == 0 ||
            generation <= greatest_generation_ ||
            !set_expiry(receipt_time_ns)) {
            return false;
        }
        greatest_generation_ = generation;
        active_generation_ = generation;
        renewal_sequence_ = 0;
        active_ = true;
        return true;
    }

    // Accept only a fresh sequence for the active, unexpired generation. A
    // delayed renewal cannot revive an expired or superseded experiment.
    bool renew(const std::uint64_t generation, const std::uint64_t sequence,
               const std::int64_t receipt_time_ns) noexcept
    {
        if (!valid(receipt_time_ns) || generation != active_generation_ ||
            sequence <= renewal_sequence_ || !set_expiry(receipt_time_ns)) {
            return false;
        }
        renewal_sequence_ = sequence;
        return true;
    }

    /// Revoke authority immediately without allowing the generation to restart.
    void revoke() noexcept
    {
        active_ = false;
        expiry_time_ns_ = 0;
    }

    /// Return true only before the active generation's monotonic expiry.
    bool valid(const std::int64_t now_ns) const noexcept
    {
        return active_ && now_ns >= 0 && now_ns < expiry_time_ns_;
    }

    /// Return the deadline used by telemetry and expiry diagnostics.
    std::int64_t expiry_time_ns() const noexcept { return expiry_time_ns_; }

    /// Return the current generation, or zero when no generation has started.
    std::uint64_t active_generation() const noexcept
    {
        return active_generation_;
    }

private:
    /// Set expiry with checked addition so overflow cannot create long authority.
    bool set_expiry(const std::int64_t receipt_time_ns) noexcept
    {
        if (receipt_time_ns < 0 ||
            receipt_time_ns >
                std::numeric_limits<std::int64_t>::max() - duration_ns_) {
            return false;
        }
        expiry_time_ns_ = receipt_time_ns + duration_ns_;
        return true;
    }

    std::int64_t duration_ns_ = 0;
    std::int64_t expiry_time_ns_ = 0;
    std::uint64_t greatest_generation_ = 0;
    std::uint64_t active_generation_ = 0;
    std::uint64_t renewal_sequence_ = 0;
    bool active_ = false;
};

/// Runtime output plus canonical timing telemetry for one scheduled release.
struct ScheduledRuntimeResult {
    SchedulerRelease release {};
    RuntimeStepResult runtime {};
    TimingTelemetry timing {};
    bool execution_clock_valid = false;
};

/// Add scheduler/lease health and timing measurements around RuntimeEngine.
class ScheduledRuntime {
public:
    // References remain externally owned. deadline_tolerance_ns is maximum
    // permitted wake lateness before the release is also marked as a fault.
    ScheduledRuntime(RuntimeEngine& engine, MonotonicClock& clock,
                     SupervisorLease& lease,
                     const std::int64_t deadline_tolerance_ns) noexcept
        : engine_(engine), clock_(clock), lease_(lease),
          deadline_tolerance_ns_(std::max<std::int64_t>(
              0, deadline_tolerance_ns))
    {
    }

    // Execute one already-released period. Waiting remains a scheduler concern,
    // letting the daemon inspect signals after an interrupted absolute sleep.
    ScheduledRuntimeResult execute(const SchedulerRelease& release,
                                   RuntimeHealth health,
                                   const double dt_s) noexcept
    {
        ScheduledRuntimeResult result {};
        result.release = release;
        health.deadline_missed =
            health.deadline_missed ||
            release.lateness_ns > deadline_tolerance_ns_;
        health.supervisor_lease_valid =
            health.supervisor_lease_valid && lease_.valid(release.wake_time_ns);
        result.runtime = engine_.step(health, dt_s);
        const std::int64_t end_time_ns = clock_.now_ns();

        result.timing.sequence = ++sequence_;
        result.timing.release_time_ns = release.release_time_ns;
        result.timing.acquisition_time_ns =
            result.runtime.raw_sample.timestamp_ns;
        result.timing.lateness_ns = release.lateness_ns;
        result.timing.skipped_periods = release.skipped_periods;
        result.timing.requested_action = result.runtime.requested_action;
        result.timing.applied_action = result.runtime.applied_action;
        if (end_time_ns >= release.wake_time_ns && release.wake_time_ns >= 0) {
            result.timing.execution_time_ns =
                end_time_ns - release.wake_time_ns;
            result.execution_clock_valid = true;
        }
        return result;
    }

private:
    RuntimeEngine& engine_;
    MonotonicClock& clock_;
    SupervisorLease& lease_;
    std::int64_t deadline_tolerance_ns_ = 0;
    std::uint64_t sequence_ = 0;
};

} // namespace pidpendulum
