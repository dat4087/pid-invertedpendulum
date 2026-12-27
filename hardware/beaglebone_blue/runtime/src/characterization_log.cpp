#include <pidpendulum/characterization_log.hpp>
#include <pidpendulum/wire.hpp>

#include <fcntl.h>
#include <unistd.h>

#include <cstdio>

namespace pidpendulum {

bool CharacterizationLogQueue::publish(
    const CharacterizationLogRecord& record) noexcept
{
    const std::size_t head = head_.load(std::memory_order_relaxed);
    const std::size_t next = increment(head);
    if (next == tail_.load(std::memory_order_acquire)) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    entries_[head] = record;
    head_.store(next, std::memory_order_release);
    return true;
}

bool CharacterizationLogQueue::consume(CharacterizationLogRecord& record) noexcept
{
    const std::size_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {
        return false;
    }
    record = entries_[tail];
    tail_.store(increment(tail), std::memory_order_release);
    return true;
}

namespace {

/// Expand fixed-size wire bytes into lowercase hex without dynamic allocation.
template <std::size_t Size>
std::array<char, Size * 2U + 1U> hex(const std::array<std::uint8_t, Size>& input)
{
    constexpr char digits[] = "0123456789abcdef";
    std::array<char, Size * 2U + 1U> output {};
    for (std::size_t index = 0; index < Size; ++index) {
        output[index * 2U] = digits[input[index] >> 4U];
        output[index * 2U + 1U] = digits[input[index] & 0x0fU];
    }
    return output;
}

/// Write one canonical-key-order JSON object; all enum fields remain numeric.
bool write_record(FILE* stream, const CharacterizationLogRecord& record) noexcept
{
    const auto raw_wire = hex(wire::encode(record.raw_sample));
    const auto state_wire = hex(wire::encode(record.estimated_state));
    const auto requested_wire = hex(wire::encode(record.requested_action));
    const auto applied_wire = hex(wire::encode(record.applied_action));
    return std::fprintf(
               stream,
               "{\"type\":\"telemetry\",\"record_schema_version\":1,"
               "\"backend\":\"blue\",\"tick\":%llu,"
               "\"release_time_ns\":%lld,\"runtime_state\":%u,"
               "\"faults\":%u,\"raw_sequence\":%llu,"
               "\"sample_time_ns\":%lld,\"raw_validity\":%u,"
               "\"arm_count\":%lld,\"pendulum_adc\":%u,"
               "\"battery_v\":%.17g,\"state_validity\":%u,"
               "\"arm_position_rad\":%.17g,\"arm_velocity_rad_s\":%.17g,"
               "\"pendulum_position_rad\":%.17g,"
               "\"pendulum_velocity_rad_s\":%.17g,"
               "\"requested_bridge\":%u,\"requested_duty\":%.17g,"
               "\"applied_bridge\":%u,\"applied_duty\":%.17g,"
               "\"configured\":%u,\"estimator_primed\":%u,"
               "\"recipe_complete\":%u,\"recipe_aborted\":%u,"
               "\"elapsed_drive_s\":%.17g,"
               "\"controller_phase\":%u,"
               "\"identification_condition_index\":%llu,"
               "\"identification_target_direction\":%d,"
               "\"identification_target_energy_scale\":%.17g,"
               "\"identification_complete\":%u,"
               "\"target_arm_position_rad\":%.17g,"
               "\"target_arm_velocity_rad_s\":%.17g,"
               "\"pendulum_innovation_rad\":%.17g,"
               "\"pendulum_innovation_gate_rad\":%.17g,"
               "\"consecutive_pendulum_rejections\":%llu,"
               "\"pendulum_prediction_valid\":%u,"
               "\"pendulum_reacquisition_progress\":%llu,"
               "\"completed_pendulum_reacquisitions\":%llu,"
               "\"balance_observer_arm_position_rad\":%.17g,"
               "\"balance_observer_pendulum_position_rad\":%.17g,"
               "\"balance_observer_arm_velocity_rad_s\":%.17g,"
               "\"balance_observer_pendulum_velocity_rad_s\":%.17g,"
               "\"balance_arm_position_voltage_v\":%.17g,"
               "\"balance_pendulum_position_voltage_v\":%.17g,"
               "\"balance_arm_velocity_voltage_v\":%.17g,"
               "\"balance_pendulum_velocity_voltage_v\":%.17g,"
               "\"balance_requested_voltage_v\":%.17g,"
               "\"balance_limited_linear_voltage_v\":%.17g,"
               "\"balance_compensation_voltage_v\":%.17g,"
               "\"raw_sample_wire\":\"%s\","
               "\"estimated_state_wire\":\"%s\","
               "\"requested_action_wire\":\"%s\","
               "\"applied_action_wire\":\"%s\"}\n",
               static_cast<unsigned long long>(record.tick),
               static_cast<long long>(record.release_time_ns),
               static_cast<unsigned>(record.runtime_state),
               static_cast<unsigned>(record.faults),
               static_cast<unsigned long long>(record.raw_sample.sequence),
               static_cast<long long>(record.raw_sample.timestamp_ns),
               static_cast<unsigned>(record.raw_sample.validity),
               static_cast<long long>(record.raw_sample.arm_encoder_count),
               static_cast<unsigned>(record.raw_sample.pendulum_adc_count),
               record.raw_sample.battery_voltage_v,
               static_cast<unsigned>(record.estimated_state.validity),
               record.estimated_state.arm_position_rad,
               record.estimated_state.arm_velocity_rad_s,
               record.estimated_state.pendulum_position_rad,
               record.estimated_state.pendulum_velocity_rad_s,
               static_cast<unsigned>(record.requested_action.bridge_mode),
               record.requested_action.duty,
               static_cast<unsigned>(record.applied_action.bridge_mode),
               record.applied_action.duty, record.configured ? 1U : 0U,
               record.estimator_primed ? 1U : 0U,
               record.recipe_complete ? 1U : 0U,
               record.recipe_aborted ? 1U : 0U, record.elapsed_drive_s,
               static_cast<unsigned>(record.controller_phase),
               static_cast<unsigned long long>(
                   record.identification_condition_index),
               record.identification_target_direction,
               record.identification_target_energy_scale,
               record.identification_complete ? 1U : 0U,
               record.target_arm_position_rad,
               record.target_arm_velocity_rad_s,
               record.pendulum_innovation_rad,
               record.pendulum_innovation_gate_rad,
               static_cast<unsigned long long>(
                   record.consecutive_pendulum_rejections),
               record.pendulum_prediction_valid ? 1U : 0U,
               static_cast<unsigned long long>(
                   record.pendulum_reacquisition_progress),
               static_cast<unsigned long long>(
                   record.completed_pendulum_reacquisitions),
               record.balance_observer_state[0],
               record.balance_observer_state[1],
               record.balance_observer_state[2],
               record.balance_observer_state[3],
               record.balance_feedback_voltage_terms[0],
               record.balance_feedback_voltage_terms[1],
               record.balance_feedback_voltage_terms[2],
               record.balance_feedback_voltage_terms[3],
               record.balance_requested_voltage_v,
               record.balance_limited_linear_voltage_v,
               record.balance_compensation_voltage_v,
               raw_wire.data(), state_wire.data(), requested_wire.data(),
               applied_wire.data()) > 0;
}

} // namespace

bool write_characterization_log(const std::string& path,
                                const std::string& recipe_id,
                                CharacterizationLogQueue& queue,
                                const std::atomic<bool>& stop_requested,
                                std::atomic<bool>& ready) noexcept
{
    ready.store(false);
    const int descriptor = open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0640);
    if (descriptor < 0) {
        return false;
    }
    FILE* stream = fdopen(descriptor, "w");
    if (stream == nullptr) {
        close(descriptor);
        return false;
    }
    bool success = std::fprintf(
                       stream,
                       "{\"type\":\"metadata\","
                       "\"log_schema_version\":1,"
                       "\"contract_schema_version\":%u,"
                       "\"recipe_id\":\"%s\","
                       "\"timebase\":\"CLOCK_MONOTONIC\"}\n",
                       static_cast<unsigned>(contract_schema_version),
                       recipe_id.c_str()) > 0;
    if (!success || std::fflush(stream) != 0) {
        std::fclose(stream);
        return false;
    }
    ready.store(true);
    CharacterizationLogRecord record {};
    for (;;) {
        bool consumed = false;
        while (queue.consume(record)) {
            consumed = true;
            success = write_record(stream, record) && success;
        }
        if (stop_requested.load()) {
            break;
        }
        if (!consumed) {
            usleep(1000);
        }
    }
    success = std::fprintf(stream,
                           "{\"type\":\"summary\","
                           "\"dropped_records\":%llu}\n",
                           static_cast<unsigned long long>(queue.dropped())) > 0 &&
              success;
    success = std::fflush(stream) == 0 && success;
    // A completed experiment is evidence, not disposable console output. Force
    // the file through the kernel before reporting success so an immediate
    // board reboot cannot turn an already-qualified log into a zero-byte file.
    success = fsync(descriptor) == 0 && success;
    success = std::fclose(stream) == 0 && success;
    ready.store(false);
    return success;
}

} // namespace pidpendulum
