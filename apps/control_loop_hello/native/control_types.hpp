#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>

namespace control_loop_hello {

constexpr std::int64_t nanoseconds_per_second = 1'000'000'000;
constexpr std::int64_t control_period_ns = 5'000'000;
constexpr std::int64_t heartbeat_timeout_ns = nanoseconds_per_second;
constexpr std::uint64_t blink_half_period_ticks = 100;

enum class ControllerState {
    disarmed,
    active,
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
    std::atomic<bool> enable_requested{false};
    std::atomic<bool> shutdown_requested{false};
    std::atomic<std::int64_t> last_heartbeat_ns{0};
};

struct Telemetry {
    std::uint64_t sequence = 0;
    std::uint64_t tick_count = 0;
    std::uint64_t missed_deadlines = 0;
    std::int64_t maximum_lateness_ns = 0;
    ControllerState state = ControllerState::disarmed;
    StopReason reason = StopReason::startup;
    bool led_on = false;
    bool realtime_scheduling = false;
    bool memory_locked = false;
};

class TelemetryStore final {
public:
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
const char* to_string(ControllerState state);
const char* to_string(StopReason reason);

} // namespace control_loop_hello
