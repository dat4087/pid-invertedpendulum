#include <pidpendulum/runtime.hpp>

#include <cassert>
#include <cmath>
#include <limits>

namespace {

using namespace pidpendulum;

constexpr Validity complete_state_validity =
    Validity::arm_position | Validity::pendulum_position |
    Validity::arm_velocity | Validity::pendulum_velocity;

// Build the smallest state accepted by the default Phase 3 safety policy. Test
// cases mutate this baseline so each failure has one explicit cause.
EstimatedState valid_state()
{
    EstimatedState state {};
    state.validity = complete_state_validity;
    return state;
}

// Protect the central lifecycle invariant: motor intent propagates only while
// explicitly armed, and any fault removes authority until authorized reset.
void test_mode_manager_fails_closed_and_latches_faults()
{
    ModeManager manager;
    assert(manager.state() == RuntimeState::boot);
    assert(!manager.motor_output_permitted());
    assert(!manager.arm_manual(true));
    assert(manager.complete_boot(true));
    assert(manager.state() == RuntimeState::disarmed);
    Action drive {};
    drive.bridge_mode = BridgeMode::drive;
    drive.duty = 0.1;
    assert(manager.authorize(drive).bridge_mode == BridgeMode::standby);
    assert(!manager.arm_manual(false));
    assert(manager.arm_manual(true));
    assert(manager.motor_output_permitted());
    assert(manager.authorize(drive).bridge_mode == BridgeMode::drive);

    manager.enter_fault(Fault::stale_sample);
    manager.enter_fault(Fault::deadline_missed);
    assert(manager.state() == RuntimeState::fault);
    assert(has_fault(manager.latched_faults(), Fault::stale_sample));
    assert(has_fault(manager.latched_faults(), Fault::deadline_missed));
    assert(!manager.motor_output_permitted());
    assert(manager.authorize(drive).bridge_mode == BridgeMode::standby);
    assert(!manager.reset_faults(false));
    assert(manager.reset_faults(true));
    assert(manager.state() == RuntimeState::disarmed);

    manager.begin_shutdown();
    manager.enter_fault(Fault::backend_error);
    assert(manager.state() == RuntimeState::shutdown);
    assert(!manager.arm_manual(true));
}

// A failed self-test must not fall through to DISARMED as though boot succeeded;
// recovery requires the same explicit safe-state reset used by runtime faults.
void test_failed_boot_requires_explicit_fault_reset()
{
    ModeManager manager;
    assert(!manager.complete_boot(false));
    assert(manager.state() == RuntimeState::fault);
    assert(has_fault(manager.latched_faults(), Fault::backend_error));
    assert(manager.reset_faults(true));
    assert(manager.state() == RuntimeState::disarmed);
}

// Validity flags alone are insufficient: missing fields, non-finite values,
// upstream faults, and an unsafe fault policy must all produce latched STANDBY.
void test_safety_supervisor_latches_invalid_state_and_upstream_faults()
{
    StateSafetySupervisor supervisor;
    Action drive {};
    drive.bridge_mode = BridgeMode::drive;
    drive.duty = 0.2;
    assert(supervisor.filter(valid_state(), drive).bridge_mode == BridgeMode::drive);

    EstimatedState incomplete = valid_state();
    incomplete.validity = Validity::arm_position;
    const Action safe = supervisor.filter(incomplete, drive);
    assert(safe.bridge_mode == BridgeMode::standby);
    assert(safe.duty == 0.0);
    assert(has_fault(supervisor.latched_faults(), Fault::sensor_invalid));

    // A subsequent valid state cannot silently clear a safety fault.
    assert(supervisor.filter(valid_state(), drive).bridge_mode == BridgeMode::standby);
    supervisor.reset();
    EstimatedState stale = valid_state();
    stale.faults = Fault::stale_sample;
    assert(supervisor.filter(stale, drive).bridge_mode == BridgeMode::standby);
    assert(has_fault(supervisor.latched_faults(), Fault::stale_sample));

    supervisor.reset();
    EstimatedState nonfinite = valid_state();
    nonfinite.arm_velocity_rad_s =
        std::numeric_limits<double>::infinity();
    assert(supervisor.filter(nonfinite, drive).bridge_mode ==
           BridgeMode::standby);
    assert(has_fault(supervisor.latched_faults(), Fault::sensor_invalid));

    StateSafetySupervisor invalid_policy(
        SafetyPolicy {complete_state_validity, BridgeMode::drive});
    assert(invalid_policy.filter(incomplete, drive).bridge_mode ==
           BridgeMode::standby);
}

// The pendulum speed envelope is native safety policy, not a convention left
// to an individual swing-up controller. Either rotation direction at the exact
// boundary must revoke output and remain latched across later slow samples.
void test_safety_supervisor_latches_pendulum_overspeed()
{
    StateSafetySupervisor supervisor(
        SafetyPolicy {complete_state_validity, BridgeMode::standby, 27.0});
    Action drive {};
    drive.bridge_mode = BridgeMode::drive;
    drive.duty = 0.2;

    EstimatedState state = valid_state();
    state.pendulum_velocity_rad_s = 26.999;
    assert(supervisor.filter(state, drive).bridge_mode == BridgeMode::drive);

    state.pendulum_velocity_rad_s = -27.0;
    assert(supervisor.filter(state, drive).bridge_mode == BridgeMode::standby);
    assert(has_fault(supervisor.latched_faults(), Fault::limit_exceeded));

    supervisor.reset();
    state.pendulum_velocity_rad_s = 27.0;
    assert(supervisor.filter(state, drive).bridge_mode == BridgeMode::standby);
    assert(has_fault(supervisor.latched_faults(), Fault::limit_exceeded));

    state.pendulum_velocity_rad_s = 0.0;
    assert(supervisor.filter(state, drive).bridge_mode == BridgeMode::standby);
}

// Verify magnitude and rate limits independently, then prove that leaving DRIVE
// erases history so re-arming cannot restore stale duty in a single step.
void test_output_limiter_clamps_then_slews_and_resets_on_safe_mode()
{
    DutyOutputLimiter limiter(OutputLimits {0.4, 2.0});
    Action requested {};
    requested.bridge_mode = BridgeMode::drive;
    requested.duty = 1.0;

    // At 2 duty/s and 5 ms, authority may change by only 0.01 per tick.
    Action result = limiter.apply_limits(requested, 0.005);
    assert(std::abs(result.duty - 0.01) < 1e-12);
    result = limiter.apply_limits(requested, 0.005);
    assert(std::abs(result.duty - 0.02) < 1e-12);

    Action coast {};
    coast.bridge_mode = BridgeMode::coast;
    coast.duty = 0.9; // Invalid semantic input is normalized at this boundary.
    result = limiter.apply_limits(coast, 0.005);
    assert(result.bridge_mode == BridgeMode::coast);
    assert(result.duty == 0.0);
    result = limiter.apply_limits(requested, 0.005);
    assert(std::abs(result.duty - 0.01) < 1e-12);

    DutyOutputLimiter clamp_only(OutputLimits {0.4, 1000.0});
    assert(clamp_only.apply_limits(requested, 0.005).duty == 0.4);
    requested.duty = -1.0;
    clamp_only.reset();
    assert(clamp_only.apply_limits(requested, 0.005).duty == -0.4);
}

// Malformed numeric, timing, or enum input crosses a trust boundary here and
// must become STANDBY rather than reaching a hardware backend.
void test_output_limiter_rejects_nonfinite_or_invalid_time()
{
    DutyOutputLimiter limiter(OutputLimits {0.5, 10.0});
    Action requested {};
    requested.bridge_mode = BridgeMode::drive;
    requested.duty = std::numeric_limits<double>::quiet_NaN();
    assert(limiter.apply_limits(requested, 0.005).bridge_mode ==
           BridgeMode::standby);
    requested.duty = 0.2;
    assert(limiter.apply_limits(requested, 0.0).bridge_mode ==
           BridgeMode::standby);
    requested.bridge_mode = static_cast<BridgeMode>(255);
    assert(limiter.apply_limits(requested, 0.005).bridge_mode ==
           BridgeMode::standby);
}

// A fresh or depleted battery must not change the effective motor voltage for
// a fixed controller request. Physical duty and slew limits remain final.
void test_output_limiter_normalizes_live_bus_voltage()
{
    DutyOutputLimiter limiter(OutputLimits {0.4, 1000.0, 7.4, 6.5, 9.0});
    Action requested {};
    requested.bridge_mode = BridgeMode::drive;
    requested.duty = 0.4;

    RawSample fresh {};
    fresh.validity = Validity::battery_voltage;
    fresh.battery_voltage_v = 8.2;
    limiter.observe_raw_sample(fresh);
    Action result = limiter.apply_limits(requested, 0.005);
    assert(std::abs(result.duty - 0.4 * 7.4 / 8.2) < 1e-12);
    assert(std::abs(result.duty * 8.2 - 0.4 * 7.4) < 1e-12);

    limiter.reset();
    RawSample nominal = fresh;
    nominal.battery_voltage_v = 7.4;
    limiter.observe_raw_sample(nominal);
    result = limiter.apply_limits(requested, 0.005);
    assert(std::abs(result.duty - 0.4) < 1e-12);

    // Missing or out-of-range battery data revokes DRIVE at this final boundary.
    limiter.reset();
    limiter.observe_raw_sample(RawSample {});
    assert(limiter.apply_limits(requested, 0.005).bridge_mode ==
           BridgeMode::standby);
    fresh.battery_voltage_v = 9.1;
    limiter.observe_raw_sample(fresh);
    assert(limiter.apply_limits(requested, 0.005).bridge_mode ==
           BridgeMode::standby);
}

// A shadow runtime must retain requested intent in RuntimeEngine telemetry but
// independently guarantee that its final backend-facing action is STANDBY.
void test_standby_output_limiter_removes_all_authority()
{
    StandbyOutputLimiter limiter;
    Action drive {};
    drive.bridge_mode = BridgeMode::drive;
    drive.duty = -0.8;
    const Action result = limiter.apply_limits(drive, 0.005);
    assert(result.bridge_mode == BridgeMode::standby);
    assert(result.duty == 0.0);
}

// Disabled output is invariant, while manual reset must erase both its enable
// state and stored duty so a new experiment cannot inherit old operator intent.
void test_disabled_and_manual_controllers_reset_safe()
{
    DisabledController disabled;
    assert(disabled.step(valid_state(), 0.005).bridge_mode ==
           BridgeMode::standby);

    ManualController manual;
    manual.set_request(-0.3, true);
    Action requested = manual.step(valid_state(), 0.005);
    assert(requested.bridge_mode == BridgeMode::drive);
    assert(requested.duty == -0.3);
    manual.reset();
    assert(manual.step(valid_state(), 0.005).bridge_mode ==
           BridgeMode::standby);
}

// The native controller, rather than Python or IPC timing, must own the pulse
// deadline so a disconnected or stalled supervisor cannot extend motor output.
void test_bounded_pulse_completes_once_and_requires_safe_reset()
{
    BoundedPulseController pulse(
        BoundedPulseConfig {0.05, 0.02, 5.0, BridgeMode::coast});
    const EstimatedState state = valid_state();
    for (int tick = 0; tick < 4; ++tick) {
        const Action action = pulse.step(state, 0.005);
        assert(action.bridge_mode == BridgeMode::drive);
        assert(action.duty == 0.05);
    }
    assert(std::abs(pulse.elapsed_drive_s() - 0.02) < 1e-12);
    assert(pulse.step(state, 0.005).bridge_mode == BridgeMode::coast);
    assert(pulse.complete());
    assert(!pulse.aborted());
    assert(pulse.step(state, 0.005).bridge_mode == BridgeMode::coast);

    pulse.reset();
    assert(!pulse.complete());
    assert(pulse.step(state, 0.005).bridge_mode == BridgeMode::drive);
}

// Invalid speed or recipe data must terminate locally before final lifecycle,
// safety, slew, and backend boundaries independently apply their own checks.
void test_bounded_pulse_aborts_on_overspeed_or_invalid_configuration()
{
    BoundedPulseController pulse(
        BoundedPulseConfig {-0.04, 0.05, 2.0, BridgeMode::standby});
    EstimatedState state = valid_state();
    state.arm_velocity_rad_s = 2.0;
    assert(pulse.step(state, 0.005).bridge_mode == BridgeMode::standby);
    assert(pulse.aborted());
    state.arm_velocity_rad_s = 0.0;
    assert(pulse.step(state, 0.005).bridge_mode == BridgeMode::standby);

    BoundedPulseController invalid(
        BoundedPulseConfig {0.1, 0.0, 2.0, BridgeMode::drive});
    assert(invalid.step(valid_state(), 0.005).bridge_mode ==
           BridgeMode::standby);
    assert(invalid.aborted());
}

// A compound characterization must keep COAST/BRAKE applied for its complete
// native-owned interval; a one-tick terminal action cannot measure decay.
void test_drive_then_terminal_controller_owns_both_timed_phases()
{
    DriveThenTerminalController controller(
        DriveThenTerminalConfig {0.25, 0.010, 0.015, 10.0,
                                 BridgeMode::brake});
    const EstimatedState state = valid_state();
    for (int tick = 0; tick < 2; ++tick) {
        const Action action = controller.step(state, 0.005);
        assert(action.bridge_mode == BridgeMode::drive);
        assert(action.duty == 0.25);
    }
    for (int tick = 0; tick < 3; ++tick) {
        const Action action = controller.step(state, 0.005);
        assert(action.bridge_mode == BridgeMode::brake);
        assert(action.duty == 0.0);
    }
    assert(controller.step(state, 0.005).bridge_mode == BridgeMode::standby);
    assert(controller.complete());
    assert(!controller.aborted());
    assert(std::abs(controller.elapsed_drive_s() - 0.010) < 1.0e-12);
    assert(std::abs(controller.elapsed_terminal_s() - 0.015) < 1.0e-12);
}

// Invalid modes and overspeed must substitute STANDBY and permanently abort;
// neither failure may enter or resume a powered/terminal phase.
void test_drive_then_terminal_controller_fails_closed()
{
    DriveThenTerminalController invalid(
        DriveThenTerminalConfig {0.25, 1.0, 1.0, 10.0,
                                 BridgeMode::standby});
    assert(invalid.step(valid_state(), 0.005).bridge_mode ==
           BridgeMode::standby);
    assert(invalid.aborted());

    DriveThenTerminalController overspeed(
        DriveThenTerminalConfig {0.25, 1.0, 1.0, 2.0,
                                 BridgeMode::coast});
    EstimatedState fast = valid_state();
    fast.arm_velocity_rad_s = 2.0;
    assert(overspeed.step(fast, 0.005).bridge_mode == BridgeMode::standby);
    assert(overspeed.aborted());
}

} // namespace

// Run every allocation-free unit case without introducing a test framework
// dependency on the resource-constrained BeagleBone target.
int main()
{
    test_mode_manager_fails_closed_and_latches_faults();
    test_failed_boot_requires_explicit_fault_reset();
    test_safety_supervisor_latches_invalid_state_and_upstream_faults();
    test_safety_supervisor_latches_pendulum_overspeed();
    test_output_limiter_clamps_then_slews_and_resets_on_safe_mode();
    test_output_limiter_rejects_nonfinite_or_invalid_time();
    test_output_limiter_normalizes_live_bus_voltage();
    test_standby_output_limiter_removes_all_authority();
    test_disabled_and_manual_controllers_reset_safe();
    test_bounded_pulse_completes_once_and_requires_safe_reset();
    test_bounded_pulse_aborts_on_overspeed_or_invalid_configuration();
    test_drive_then_terminal_controller_owns_both_timed_phases();
    test_drive_then_terminal_controller_fails_closed();
    return 0;
}
