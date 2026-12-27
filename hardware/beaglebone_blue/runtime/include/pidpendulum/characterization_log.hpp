#pragma once

// Fixed-capacity transfer from the 200 Hz control owner to a non-real-time
// JSONL writer. Publishing performs no allocation, file access, or waiting.

#include <pidpendulum/contracts.hpp>
#include <pidpendulum/runtime.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>

namespace pidpendulum {

/// One self-contained characterization observation with explicit SI units.
struct CharacterizationLogRecord {
    std::uint64_t tick = 0;
    std::int64_t release_time_ns = 0;
    RuntimeState runtime_state = RuntimeState::boot;
    Fault faults = Fault::none;
    RawSample raw_sample {};
    EstimatedState estimated_state {};
    Action requested_action {};
    Action applied_action {};
    bool configured = false;
    bool estimator_primed = false;
    bool recipe_complete = false;
    bool recipe_aborted = false;
    double elapsed_drive_s = 0.0;
    std::uint8_t controller_phase = 0;
    std::uint64_t identification_condition_index = 0;
    int identification_target_direction = 0;
    double identification_target_energy_scale = 0.0;
    bool identification_complete = false;
    double target_arm_position_rad = 0.0;
    double target_arm_velocity_rad_s = 0.0;
    double pendulum_innovation_rad = 0.0;
    double pendulum_innovation_gate_rad = 0.0;
    std::uint64_t consecutive_pendulum_rejections = 0;
    bool pendulum_prediction_valid = false;
    std::uint64_t pendulum_reacquisition_progress = 0;
    std::uint64_t completed_pendulum_reacquisitions = 0;
    // Local balance diagnostics use canonical state order: arm position,
    // pendulum position, arm rate, and pendulum rate.
    std::array<double, 4> balance_observer_state {};
    std::array<double, 4> balance_feedback_voltage_terms {};
    double balance_requested_voltage_v = 0.0;
    double balance_limited_linear_voltage_v = 0.0;
    double balance_compensation_voltage_v = 0.0;
};

/// Lock-free SPSC queue with explicit overflow accounting and no overwrite.
class CharacterizationLogQueue {
public:
    static constexpr std::size_t capacity = 1024;

    /// Publish one record or count a drop when the non-real-time writer lags.
    bool publish(const CharacterizationLogRecord& record) noexcept;
    /// Consume the oldest record; only the single writer thread may call this.
    bool consume(CharacterizationLogRecord& record) noexcept;
    /// Return records rejected to preserve bounded control-thread execution.
    std::uint64_t dropped() const noexcept { return dropped_.load(); }

private:
    /// Advance one ring position without modulo in the periodic path.
    static constexpr std::size_t increment(std::size_t value) noexcept
    {
        return value + 1U == capacity ? 0U : value + 1U;
    }

    std::array<CharacterizationLogRecord, capacity> entries_ {};
    alignas(64) std::atomic<std::size_t> head_ {0};
    alignas(64) std::atomic<std::size_t> tail_ {0};
    std::atomic<std::uint64_t> dropped_ {0};
};

// Create a new JSONL file without overwriting prior evidence, write a metadata
// record followed by telemetry records, and drain the queue before returning.
// The caller owns the queue and stop flag for the complete call duration.
bool write_characterization_log(const std::string& path,
                                const std::string& recipe_id,
                                CharacterizationLogQueue& queue,
                                const std::atomic<bool>& stop_requested,
                                std::atomic<bool>& ready) noexcept;

} // namespace pidpendulum
