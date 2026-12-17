#pragma once

// Shared, hardware-independent contracts for the control and IPC threads.
//
// The future pendulum daemon will replace the LED-specific behavior but retain
// this ownership pattern: IPC writes a small atomic command mailbox, the
// deterministic loop is the only command consumer, and telemetry crosses back
// through a synchronized snapshot. No Python object enters the control thread.

#include <atomic>
#include <cstdint>
#include <mutex>

#include <pidpendulum/contracts.hpp>

namespace control_loop_hello {

// All timing constants use integer nanoseconds so the native loop does not mix
// units or accumulate floating-point period error. 5,000,000 ns is 200 Hz.
constexpr std::int64_t nanoseconds_per_second = 1'000'000'000;
constexpr std::int64_t control_period_ns = 5'000'000;
constexpr std::int64_t heartbeat_timeout_ns = nanoseconds_per_second;
constexpr std::uint64_t blink_half_period_ticks = 100;

enum class ControllerState {
    // Output is forced safe. START plus a valid heartbeat may enter active.
    disarmed,
    // The loop owns and updates the output on every 5 ms iteration.
    active,
    // A native timing or backend error has latched; START cannot clear it.
    fault,
};

enum class StopReason {
    startup,
    user_request,
    heartbeat_timeout,
    backend_error,
    shutdown,
};

struct CommandMailbox {
    // These atomics form a deliberately tiny one-way IPC-to-control contract.
    // Sequential consistency (the default memory order) is conservative and
    // sufficient at 200 Hz; a later binary protocol can refine this contract.
    std::atomic<bool> enable_requested{false};
    std::atomic<bool> shutdown_requested{false};
    std::atomic<std::int64_t> last_heartbeat_ns{0};
};

struct Telemetry {
    // sequence changes on each publication and lets consumers detect updates.
    std::uint64_t sequence = 0;
    std::uint64_t tick_count = 0;
    std::uint64_t missed_deadlines = 0;
    std::int64_t maximum_lateness_ns = 0;
    ControllerState state = ControllerState::disarmed;
    StopReason reason = StopReason::startup;
    bool led_on = false;
    bool realtime_scheduling = false;
    bool memory_locked = false;
    // Canonical per-iteration timing and action data shared with future
    // simulation/replay logs. Existing aggregate fields remain for the stable
    // hello-world STATUS protocol.
    pidpendulum::TimingTelemetry timing {};
};

class TelemetryStore final {
public:
    // The mutex is acceptable for this demonstration because snapshots are
    // tiny and IPC holds it only for a copy. Production telemetry must be
    // proven nonblocking before the loop is considered hard real time.
    void publish(const Telemetry& telemetry)
    {
        std::lock_guard<std::mutex> lock{mutex_};
        telemetry_ = telemetry;
    }

    Telemetry snapshot() const
    {
        std::lock_guard<std::mutex> lock{mutex_};
        return telemetry_;
    }

private:
    mutable std::mutex mutex_;
    Telemetry telemetry_;
};

std::int64_t monotonic_time_ns();
// Stable wire-format spellings used in human-readable STATUS responses.
const char* to_string(ControllerState state);
const char* to_string(StopReason reason);

} // namespace control_loop_hello
