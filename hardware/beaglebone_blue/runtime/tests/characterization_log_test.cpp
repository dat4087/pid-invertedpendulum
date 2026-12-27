#include <pidpendulum/characterization_log.hpp>

#include <unistd.h>

#include <atomic>
#include <cassert>
#include <fstream>
#include <iterator>
#include <string>

namespace {
using namespace pidpendulum;

// Queue overflow must never block or overwrite older evidence; it is reported
// explicitly so a run with incomplete telemetry cannot pass its acceptance gate.
void test_queue_overflow_is_counted()
{
    CharacterizationLogQueue queue;
    CharacterizationLogRecord record {};
    for (std::size_t index = 0;
         index < CharacterizationLogQueue::capacity - 1U; ++index) {
        record.tick = index + 1U;
        assert(queue.publish(record));
    }
    assert(!queue.publish(record));
    assert(queue.dropped() == 1U);
    for (std::size_t index = 0;
         index < CharacterizationLogQueue::capacity - 1U; ++index) {
        CharacterizationLogRecord consumed {};
        assert(queue.consume(consumed));
        assert(consumed.tick == index + 1U);
    }
}

// The writer must create machine-readable metadata, telemetry, and a loss
// summary while refusing to replace an existing experiment artifact.
void test_writer_creates_once_and_drains()
{
    const std::string path =
        "/tmp/pidpendulum-characterization-log-" +
        std::to_string(static_cast<long long>(getpid())) + ".jsonl";
    unlink(path.c_str());
    CharacterizationLogQueue queue;
    CharacterizationLogRecord record {};
    record.tick = 1;
    record.raw_sample.sequence = 7;
    record.raw_sample.battery_voltage_v = 7.5;
    record.pendulum_innovation_rad = 0.125;
    record.pendulum_innovation_gate_rad = 0.03;
    record.consecutive_pendulum_rejections = 4;
    record.identification_condition_index = 2;
    record.identification_target_direction = -1;
    record.identification_target_energy_scale = 1.04;
    record.identification_complete = true;
    record.pendulum_reacquisition_progress = 3;
    record.balance_feedback_voltage_terms = {0.1, -0.2, 0.3, -0.4};
    record.balance_requested_voltage_v = -0.2;
    record.balance_limited_linear_voltage_v = -0.2;
    record.balance_compensation_voltage_v = -0.45;
    assert(queue.publish(record));
    std::atomic<bool> stop {true};
    std::atomic<bool> ready {false};
    assert(write_characterization_log(path, "test-recipe", queue, stop, ready));
    std::ifstream stream(path);
    const std::string contents((std::istreambuf_iterator<char>(stream)),
                               std::istreambuf_iterator<char>());
    assert(contents.find("\"type\":\"metadata\"") != std::string::npos);
    assert(contents.find("\"type\":\"telemetry\"") != std::string::npos);
    assert(contents.find("\"battery_v\":7.5") != std::string::npos);
    assert(contents.find("\"pendulum_innovation_rad\":0.125") !=
           std::string::npos);
    assert(contents.find("\"consecutive_pendulum_rejections\":4") !=
           std::string::npos);
    assert(contents.find("\"identification_condition_index\":2") !=
           std::string::npos);
    assert(contents.find("\"identification_target_direction\":-1") !=
           std::string::npos);
    assert(contents.find("\"identification_target_energy_scale\":1.04") !=
           std::string::npos);
    assert(contents.find("\"identification_complete\":1") !=
           std::string::npos);
    assert(contents.find("\"pendulum_reacquisition_progress\":3") !=
           std::string::npos);
    assert(contents.find("\"balance_arm_position_voltage_v\":0.1") !=
           std::string::npos);
    assert(contents.find("\"balance_requested_voltage_v\":-0.2") !=
           std::string::npos);
    assert(contents.find("\"balance_compensation_voltage_v\":-0.45") !=
           std::string::npos);
    assert(contents.find("\"dropped_records\":0") != std::string::npos);
    assert(!write_characterization_log(path, "test-recipe", queue, stop, ready));
    assert(unlink(path.c_str()) == 0);
}

} // namespace

/// Run logging-boundary tests without target hardware or realtime privileges.
int main()
{
    test_queue_overflow_is_counted();
    test_writer_creates_once_and_drains();
    return 0;
}
