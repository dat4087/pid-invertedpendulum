#include "control_loop.hpp"

// Implementation of the timing-critical side of the demonstration. This file
// intentionally contains no sockets, Python integration, or command parsing.

#include <robotcontrol.h>

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <iostream>

namespace control_loop_hello {
namespace {

timespec from_nanoseconds(const std::int64_t nanoseconds)
{
    // POSIX absolute sleeps accept timespec. Explicit casts document the
    // platform ABI conversion and keep 32-bit ARM builds warning-free.
    return timespec{
        static_cast<time_t>(nanoseconds / nanoseconds_per_second),
        static_cast<long>(nanoseconds % nanoseconds_per_second)};
}

bool enable_realtime_scheduling()
{
    // Priority 50 leaves room above and below this demonstration. Production
    // priorities must be selected after auditing every system real-time task.
    sched_param parameters {};
    parameters.sched_priority = 50;
    return pthread_setschedparam(pthread_self(), SCHED_FIFO, &parameters) == 0;
}

bool lock_process_memory()
{
    // Prevent current and future mappings from being paged after the loop has
    // started. CAP_IPC_LOCK or an appropriate RLIMIT_MEMLOCK may be required.
    return mlockall(MCL_CURRENT | MCL_FUTURE) == 0;
}

} // namespace

std::int64_t monotonic_time_ns()
{
    // CLOCK_MONOTONIC is unaffected by NTP and wall-clock adjustments, making
    // it the only clock used for deadlines and heartbeat age.
    timespec now {};
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
        return 0;
    }
    return static_cast<std::int64_t>(now.tv_sec) * nanoseconds_per_second +
           now.tv_nsec;
}

const char* to_string(const ControllerState state)
{
    switch (state) {
    case ControllerState::disarmed:
        return "DISARMED";
    case ControllerState::active:
        return "ACTIVE";
    case ControllerState::fault:
        return "FAULT";
    }
    return "UNKNOWN";
}

const char* to_string(const StopReason reason)
{
    switch (reason) {
    case StopReason::startup:
        return "startup";
    case StopReason::user_request:
        return "user_request";
    case StopReason::heartbeat_timeout:
        return "heartbeat_timeout";
    case StopReason::backend_error:
        return "backend_error";
    case StopReason::shutdown:
        return "shutdown";
    }
    return "unknown";
}

pidpendulum::Capability DryRunBackend::capabilities() const noexcept
{
    return pidpendulum::Capability::diagnostic_led;
}

pidpendulum::RawSample DryRunBackend::acquire() noexcept
{
    pidpendulum::RawSample sample;
    sample.sequence = ++sequence_;
    sample.timestamp_ns = monotonic_time_ns();
    return sample;
}

bool DryRunBackend::apply(const pidpendulum::Action&) noexcept
{
    // Accept the same typed action as hardware without touching any output.
    // This preserves loop and IPC behavior in automated board tests.
    return true;
}

RobotControlLedBackend::~RobotControlLedBackend()
{
    // Safe-state cleanup is deliberately duplicated at ownership boundaries;
    // a redundant off request is harmless, while an energized output is not.
    pidpendulum::Action safe_action;
    apply(safe_action);
}

pidpendulum::Capability RobotControlLedBackend::capabilities() const noexcept
{
    return pidpendulum::Capability::diagnostic_led;
}

pidpendulum::RawSample RobotControlLedBackend::acquire() noexcept
{
    pidpendulum::RawSample sample;
    sample.sequence = ++sequence_;
    sample.timestamp_ns = monotonic_time_ns();
    return sample;
}

bool RobotControlLedBackend::apply(const pidpendulum::Action& action) noexcept
{
    // This diagnostic adapter deliberately ignores motor duty and bridge mode:
    // no motor is connected in the hello-world slice. It maps only the
    // orthogonal diagnostic flag to the Blue's green LED. The later motor
    // backend will instead implement every bridge mode explicitly.
    return rc_led_set(RC_LED_GREEN, action.diagnostic_led_on ? 1 : 0) == 0;
}

ControlLoop::ControlLoop(CommandMailbox& commands, TelemetryStore& telemetry,
                         pidpendulum::Backend& backend,
                         volatile std::sig_atomic_t& signal_stop,
                         const LoopOptions options)
    : commands_(commands), telemetry_(telemetry), backend_(backend),
      signal_stop_(signal_stop), options_(options)
{
}

bool ControlLoop::run()
{
    // Attempt real-time facilities before publishing the first status. The
    // loop may continue in measured best-effort mode unless explicitly told to
    // require both facilities.
    Telemetry current;
    current.memory_locked = lock_process_memory();
    current.realtime_scheduling = enable_realtime_scheduling();

    if (!current.memory_locked) {
        std::cerr << "WARNING memory locking unavailable: "
                  << std::strerror(errno) << '\n';
    }
    if (!current.realtime_scheduling) {
        std::cerr << "WARNING SCHED_FIFO unavailable; running best-effort\n";
    }
    if (options_.require_realtime &&
        (!current.memory_locked || !current.realtime_scheduling)) {
        current.state = ControllerState::fault;
        current.reason = StopReason::backend_error;
        telemetry_.publish(current);
        commands_.shutdown_requested.store(true);
        return false;
    }

    // These variables are owned exclusively by the control thread. active_ticks
    // defines LED phase, while fault_latched prevents a Python START from
    // silently recovering a native failure.
    std::int64_t next_deadline_ns = monotonic_time_ns();
    std::uint64_t active_ticks = 0;
    bool was_active = false;
    bool last_led_command = false;
    bool fault_latched = false;
    StopReason disarm_reason = StopReason::startup;

    telemetry_.publish(current);

    while (!commands_.shutdown_requested.load()) {
        if (signal_stop_) {
            commands_.shutdown_requested.store(true);
            break;
        }

        // Advance the previous deadline rather than sleeping for 5 ms relative
        // to wake-up time. Absolute scheduling prevents cumulative drift.
        next_deadline_ns += control_period_ns;
        const timespec deadline = from_nanoseconds(next_deadline_ns);
        int sleep_result = 0;
        do {
            sleep_result = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME,
                                           &deadline, nullptr);
        } while (sleep_result == EINTR && !signal_stop_);

        if (sleep_result != 0 && sleep_result != EINTR) {
            std::cerr << "clock_nanosleep failed: "
                      << std::strerror(sleep_result) << '\n';
            fault_latched = true;
        }

        if (signal_stop_ || commands_.shutdown_requested.load()) {
            commands_.shutdown_requested.store(true);
            break;
        }

        // Measure wake-up latency against the requested deadline. When one or
        // more entire periods were missed, skip those deadlines rather than
        // executing a burst of stale control iterations to catch up.
        const std::int64_t now_ns = monotonic_time_ns();
        // Even this LED-only slice acquires through the common contract. Its
        // sample has no sensor-validity bits, making absent data unambiguous.
        const pidpendulum::RawSample sample = backend_.acquire();
        current.timing.schema_version = pidpendulum::contract_schema_version;
        current.timing.sequence = current.tick_count + 1;
        current.timing.release_time_ns = next_deadline_ns;
        current.timing.acquisition_time_ns = sample.timestamp_ns;
        const std::int64_t lateness_ns = std::max<std::int64_t>(
            0, now_ns - next_deadline_ns);
        current.maximum_lateness_ns =
            std::max(current.maximum_lateness_ns, lateness_ns);
        if (lateness_ns >= control_period_ns) {
            const auto skipped = static_cast<std::uint64_t>(
                lateness_ns / control_period_ns);
            current.missed_deadlines += skipped;
            next_deadline_ns +=
                static_cast<std::int64_t>(skipped) * control_period_ns;
            current.timing.skipped_periods = skipped;
        } else {
            current.timing.skipped_periods = 0;
        }
        current.timing.lateness_ns = lateness_ns;

        // IPC expresses intent only. The native loop makes the final state
        // decision and independently enforces supervisor-heartbeat freshness.
        const bool enable_requested = commands_.enable_requested.load();
        bool active = enable_requested && !fault_latched;
        if (active &&
            now_ns - commands_.last_heartbeat_ns.load() >
                heartbeat_timeout_ns) {
            active = false;
            commands_.enable_requested.store(false);
            disarm_reason = StopReason::heartbeat_timeout;
        } else if (!enable_requested && was_active) {
            disarm_reason = StopReason::user_request;
        }

        if (fault_latched) {
            current.state = ControllerState::fault;
            current.reason = StopReason::backend_error;
        } else if (active) {
            current.state = ControllerState::active;
            current.reason = StopReason::startup;
        } else {
            current.state = ControllerState::disarmed;
            current.reason = disarm_reason;
        }

        // Reset phase on each disarmed-to-active transition so behavior is
        // deterministic regardless of the global tick number.
        if (active && !was_active) {
            active_ticks = 0;
        }
        const bool desired_led =
            active && ((active_ticks / blink_half_period_ticks) % 2 == 0);
        pidpendulum::Action requested_action;
        requested_action.bridge_mode =
            desired_led ? pidpendulum::BridgeMode::drive
                        : pidpendulum::BridgeMode::standby;
        requested_action.duty = desired_led ? 1.0 : 0.0;
        requested_action.diagnostic_led_on = desired_led;
        current.timing.requested_action = requested_action;
        current.timing.applied_action = requested_action;
        // Avoid redundant hardware writes, but treat any requested transition
        // failure as a latched native fault and immediately request LED off.
        // DRIVE/duty make the demonstration action resemble a future active
        // motor command, while diagnostic_led_on is the only field interpreted
        // by this temporary backend.
        if (desired_led != last_led_command) {
            if (!backend_.apply(requested_action)) {
                const pidpendulum::Action safe_action;
                backend_.apply(safe_action);
                current.timing.applied_action = safe_action;
                last_led_command = false;
                fault_latched = true;
                commands_.enable_requested.store(false);
                current.state = ControllerState::fault;
                current.reason = StopReason::backend_error;
            } else {
                last_led_command = desired_led;
            }
        }

        // Publish only after state and output decisions for this tick are
        // complete, so Python sees a coherent end-of-iteration snapshot.
        current.led_on = last_led_command;
        current.timing.execution_time_ns =
            std::max<std::int64_t>(0, monotonic_time_ns() - now_ns);
        ++current.tick_count;
        ++current.sequence;
        telemetry_.publish(current);

        if (active) {
            ++active_ticks;
        }
        was_active = active;
    }

    // Shutdown has a single observable result regardless of why the loop left:
    // output off and a final DISARMED/shutdown telemetry snapshot.
    backend_.apply(pidpendulum::Action{});
    current.led_on = false;
    current.state = ControllerState::disarmed;
    current.reason = StopReason::shutdown;
    ++current.sequence;
    telemetry_.publish(current);
    return !fault_latched;
}

} // namespace control_loop_hello
