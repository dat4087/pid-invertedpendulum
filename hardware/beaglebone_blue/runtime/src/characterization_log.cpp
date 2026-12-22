#include <pidpendulum/characterization_log.hpp>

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

/// Write one canonical-key-order JSON object; all enum fields remain numeric.
bool write_record(FILE* stream, const CharacterizationLogRecord& record) noexcept
{
    return std::fprintf(
               stream,
               "{\"type\":\"telemetry\",\"tick\":%llu,"
               "\"release_time_ns\":%lld,\"runtime_state\":%u,"
               "\"faults\":%u,\"raw_sequence\":%llu,"
               "\"sample_time_ns\":%lld,\"raw_validity\":%u,"
               "\"arm_count\":%lld,\"pendulum_adc\":%u,"
               "\"battery_v\":%.17g,\"state_validity\":%u,"
               "\"arm_position_rad\":%.17g,\"arm_velocity_rad_s\":%.17g,"
               "\"requested_bridge\":%u,\"requested_duty\":%.17g,"
               "\"applied_bridge\":%u,\"applied_duty\":%.17g,"
               "\"configured\":%u,\"estimator_primed\":%u,"
               "\"recipe_complete\":%u,\"recipe_aborted\":%u,"
               "\"elapsed_drive_s\":%.17g}\n",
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
               static_cast<unsigned>(record.requested_action.bridge_mode),
               record.requested_action.duty,
               static_cast<unsigned>(record.applied_action.bridge_mode),
               record.applied_action.duty, record.configured ? 1U : 0U,
               record.estimator_primed ? 1U : 0U,
               record.recipe_complete ? 1U : 0U,
               record.recipe_aborted ? 1U : 0U, record.elapsed_drive_s) > 0;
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
    success = std::fclose(stream) == 0 && success;
    ready.store(false);
    return success;
}

} // namespace pidpendulum
