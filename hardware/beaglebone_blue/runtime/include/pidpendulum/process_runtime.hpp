#pragma once

// Startup-only configuration, realtime setup, and systemd notification for the
// native Blue process. None of these APIs belongs inside controller algorithms.

#include <pidpendulum/contracts.hpp>

#include <cstddef>
#include <cstdint>
#include <string>

namespace pidpendulum {

/// Version-1 deployment settings consumed before backend ownership or arming.
struct RuntimeProcessConfig {
    /// Parser/schema compatibility version; only version 1 is accepted.
    std::uint16_t schema_version = 1;
    /// Deployment profile identity for logs and operator diagnostics.
    std::string runtime_id = "blue-dry-run-v1";
    /// Calibrated multiplier from controller duty to raw motor-driver duty.
    int motor_polarity = 1;
    /// Nominal interval between control releases, in monotonic nanoseconds.
    std::int64_t control_period_ns = 5'000'000;
    /// Permitted release lateness before a deadline fault, in nanoseconds.
    std::int64_t deadline_tolerance_ns = 100'000'000;
    /// Authority lifetime following a valid renewal, in nanoseconds.
    std::int64_t lease_duration_ns = 500'000'000;
    /// Intended supervisor renewal cadence, shorter than the lease duration.
    std::int64_t lease_renewal_period_ns = 100'000'000;
    /// Local PDP/1 Unix-domain socket pathname.
    std::string socket_path = "/run/pidpendulum/runtime.sock";
    /// Advisory lock pathname used to enforce single process ownership.
    std::string owner_lock_path = "/run/lock/pidpendulum-runtime.lock";
    /// Bridge state requested when safety faults; never hardware-applied here.
    BridgeMode fault_bridge_mode = BridgeMode::standby;
    /// Absolute estimated pendulum rate that revokes native motor authority.
    double maximum_pendulum_velocity_rad_s = 27.0;
    /// Fail startup unless every requested realtime facility succeeds.
    bool require_realtime = false;
    /// Request locking current and future process mappings into RAM.
    bool lock_memory = true;
    /// Touch a fixed main-thread stack region before periodic execution.
    bool prefault_stack = true;
    /// Requested SCHED_FIFO priority in the portable accepted range 1--99.
    int realtime_priority = 50;
    /// Zero runs until a signal/SHUTDOWN; positive values bound diagnostics.
    std::uint64_t maximum_ticks = 0;
};

// Parse the repository's flat YAML runtime profile. The intentionally narrow
// parser rejects YAML features not required by this schema instead of silently
// assigning surprising deployment semantics.
bool load_runtime_process_config(const std::string& path,
                                 RuntimeProcessConfig& config) noexcept;

/// Observed result of startup realtime and memory preparation.
struct RealtimeSetupStatus {
    /// True only when the calling thread entered SCHED_FIFO successfully.
    bool scheduling_enabled = false;
    /// True only when the requested mlockall operation succeeded.
    bool memory_locked = false;
    /// True after the fixed stack region was touched as requested.
    bool stack_prefaulted = false;
    /// pthread error code for failed scheduling, or zero after success.
    int scheduling_error = 0;
    /// errno captured from failed mlockall, or zero after success.
    int memory_error = 0;
};

// Attempt requested OS facilities before arming. Returns false only when
// require_realtime is true and a requested facility could not be established.
bool configure_realtime_process(const RuntimeProcessConfig& config,
                                RealtimeSetupStatus& status) noexcept;

/// Minimal systemd `sd_notify` protocol sender without a libsystemd dependency.
class SystemdNotifier {
public:
    /// Discover `NOTIFY_SOCKET`; absence leaves notifications safely disabled.
    SystemdNotifier() noexcept;

    /// Send one bounded datagram such as READY, WATCHDOG, or STOPPING.
    bool notify(const char* message) const noexcept;

    /// Report whether systemd supplied a usable notification endpoint.
    bool available() const noexcept { return !socket_path_.empty(); }

private:
    std::string socket_path_;
};

} // namespace pidpendulum
