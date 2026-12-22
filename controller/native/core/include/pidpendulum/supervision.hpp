#pragma once

// Fixed-capacity cross-thread contracts for supervisor commands and telemetry.
// One IPC thread produces commands while one control thread consumes them. One
// control thread publishes telemetry while any single IPC thread snapshots it.

#include <pidpendulum/contracts.hpp>
#include <pidpendulum/runtime.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace pidpendulum {

/// Commands accepted by the native daemon's versioned supervisor protocol.
enum class SupervisorCommandType : std::uint8_t {
    configure = 0,
    start = 1,
    renew = 2,
    stop = 3,
    reset_fault = 4,
    shutdown = 5,
};

/// Parsed command plus monotonic receipt identity needed for lease decisions.
struct SupervisorCommand {
    SupervisorCommandType type = SupervisorCommandType::stop;
    std::uint64_t generation = 0;
    std::uint64_t sequence = 0;
    std::int64_t receipt_time_ns = 0;
};

/// Bounded lock-free SPSC queue from non-real-time IPC to the control thread.
class SupervisorCommandMailbox {
public:
    static constexpr std::size_t capacity = 16;

    // Publish one command with release ordering. False means the supervisor is
    // producing faster than control can consume; callers must return BUSY.
    bool publish(const SupervisorCommand& command) noexcept
    {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        const std::size_t next = increment(head);
        if (next == tail_.load(std::memory_order_acquire)) {
            return false;
        }
        entries_[head] = command;
        head_.store(next, std::memory_order_release);
        return true;
    }

    // Consume the oldest command with acquire ordering. Only the control thread
    // calls this method, preserving the queue's SPSC ownership contract.
    bool consume(SupervisorCommand& command) noexcept
    {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return false;
        }
        command = entries_[tail];
        tail_.store(increment(tail), std::memory_order_release);
        return true;
    }

private:
    /// Wrap one ring index without division in the control path.
    static constexpr std::size_t increment(const std::size_t value) noexcept
    {
        return value + 1U == capacity ? 0U : value + 1U;
    }

    std::array<SupervisorCommand, capacity> entries_ {};
    alignas(64) std::atomic<std::size_t> head_ {0};
    alignas(64) std::atomic<std::size_t> tail_ {0};
};

/// Latest runtime state exported to the non-real-time supervisor thread.
struct SupervisorTelemetry {
    std::uint16_t schema_version = contract_schema_version;
    RuntimeState runtime_state = RuntimeState::boot;
    Fault faults = Fault::none;
    TimingTelemetry timing {};
    std::uint64_t lease_generation = 0;
    std::int64_t lease_expiry_time_ns = 0;
    bool configured = false;
    bool backend_apply_succeeded = false;
    /// Whether startup established FIFO scheduling for the control thread.
    bool realtime_scheduling = false;
    /// Whether startup locked current and future mappings into physical RAM.
    bool memory_locked = false;
    /// Latest raw acquisition; invalid fields must be interpreted via validity.
    RawSample raw_sample {};
    /// Latest arm estimate used by characterization speed protection.
    EstimatedState estimated_state {};
    /// True after normal exhaustion of the native one-shot DRIVE allowance.
    bool recipe_complete = false;
    /// True after a native recipe/timing/speed abort; sticky until reconfigure.
    bool recipe_aborted = false;
    /// Cumulative time for which the controller requested DRIVE, in seconds.
    double elapsed_drive_s = 0.0;
    /// True after at least two valid disarmed encoder samples prime velocity.
    bool estimator_primed = false;
    /// Experiment-specific phase number; zero for controllers without phases.
    std::uint8_t controller_phase = 0;
    /// Current arm position reference for trajectory/hold diagnostics.
    double target_arm_position_rad = 0.0;
    /// Current arm velocity reference for trajectory/hold diagnostics.
    double target_arm_velocity_rad_s = 0.0;
};

/// Nonblocking single-writer/single-reader triple-buffer telemetry exchange.
class SupervisorTelemetryExchange {
public:
    // Publish into the one slot that is neither currently published nor held by
    // the reader. Three slots guarantee one is always available without waiting.
    void publish(const SupervisorTelemetry& telemetry) noexcept
    {
        const int published = published_index_.load(std::memory_order_relaxed);
        const int reading = reader_index_.load(std::memory_order_acquire);
        int target = 0;
        while (target == published || target == reading) {
            ++target;
        }
        slots_[static_cast<std::size_t>(target)] = telemetry;
        published_index_.store(target, std::memory_order_release);
    }

    // Copy one coherent latest snapshot. Rechecking after claiming a slot closes
    // the race where the writer publishes between the first load and claim.
    bool snapshot(SupervisorTelemetry& telemetry) noexcept
    {
        for (;;) {
            const int published =
                published_index_.load(std::memory_order_acquire);
            if (published < 0) {
                return false;
            }
            reader_index_.store(published, std::memory_order_release);
            if (published ==
                published_index_.load(std::memory_order_acquire)) {
                telemetry = slots_[static_cast<std::size_t>(published)];
                reader_index_.store(-1, std::memory_order_release);
                return true;
            }
            reader_index_.store(-1, std::memory_order_release);
        }
    }

private:
    std::array<SupervisorTelemetry, 3> slots_ {};
    std::atomic<int> published_index_ {-1};
    std::atomic<int> reader_index_ {-1};
};

} // namespace pidpendulum
