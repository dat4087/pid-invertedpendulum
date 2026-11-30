# BeagleBone Blue rotary pendulum bring-up

Status: planned procedure; it has not yet been executed on the physical
pendulum. This is the production bring-up path. The archived STM32 procedure is
kept separately in `docs/STM32_LEGACY_BRINGUP.md`.

Do not connect motor power until the unpowered sensor checks pass. Do not
attempt balance until the bounded native motor service, independent motor-power
cutoff, watchdog, logging, and fault tests have passed.

## 1. Required hardware

- BeagleBone Blue with a supported BeagleBoard Debian image;
- current-limited 2S-compatible supply or battery arrangement;
- fuse selected for the actual wiring and approximately 1 A Blue motor
  connector limit;
- accessible physical motor-power cutoff;
- independent watchdog-controlled motor-power disconnect for autonomous use;
- motor/encoder and potentiometer adapter harness described in the architecture
  document;
- external current measurement for characterization;
- USB or network access for development; and
- eye protection and a mechanically clear test area.

The onboard motor output is normally limited to the 2S battery rail,
approximately 6 to 8.4 V. The 9 to 18 V barrel input does not make the motor
output a 12 V interface.

## 2. Proposed I/O allocation

| Function | BeagleBone Blue resource | Connector signals |
| --- | --- | --- |
| Motor | `M1` | two-pin JST-ZH H-bridge output |
| Motor encoder | `E1` / eQEP0 | GND, 3.3 V, A, B |
| Pendulum potentiometer | `AIN0` | ADC GND, VDD_ADC 1.8 V, AIN0 |
| Supply monitoring | onboard battery ADC | `rc_adc_batt()` |

The original mechanism connector cavity order is not confirmed. Identify motor
leads by resistance and verify every encoder and potentiometer conductor before
building the adapter. BeagleBone inputs are not 5 V tolerant. Verify that the
motor encoder operates at 3.3 V or install a suitable buffer/level shifter.

## 3. Inspect and record the board

With all power disconnected:

1. Photograph the Blue, adapter, mechanism connectors, and every pin-1 view.
2. Record the Blue revision and visible board identifiers.
3. Inspect for damage, solder bridges, loose weights, cable abrasion, and
   mechanical interference through the complete arm travel.
4. Continuity-test all grounds and adapter connections.
5. Verify that motor leads are isolated from encoder and ADC conductors.
6. Record fuse, wire gauge, connector types, supply limit, and watchdog wiring.

## 4. Install and identify the software baseline

Install a supported BeagleBoard Debian image. Before changing packages, record:

```sh
cat /etc/os-release
uname -a
rc_version
```

Also record the image source/date, boot media, installed `librobotcontrol`
package version, Git commit, and any kernel or device-tree changes. Confirm SSH
and time synchronization without connecting motor power.

The official Robot Control Library is the initial hardware API. Confirm the
installed version provides ADC, motor, encoder, standby/brake/free-spin, timing,
and process cleanup functions before relying on the architecture's API names.

## 5. Verify safe boot and shutdown

Keep M1 physically disconnected.

1. Power and reboot the Blue repeatedly.
2. Observe M1 with a meter or oscilloscope and record its boot/reset state.
3. Run the library's board/model and driver diagnostics.
4. Verify orderly shutdown and loss-of-power behavior.
5. Confirm that no startup service automatically enables motors.
6. Bench-test the external watchdog and power disconnect by withholding its
   heartbeat and killing its test process.

The safe state must be defined as a physical outcome, not only a software
command. A crashed process cannot issue STANDBY.

## 6. Pendulum ADC bring-up

Keep the motor disconnected. Verify the ADC harness before mating it to the
Blue:

1. Confirm ADC pin 1 is GND, pin 2 is VDD_ADC 1.8 V, and pin 3 is AIN0 against
   the actual board orientation.
2. Confirm the 5 kohm potentiometer load is acceptable for VDD_ADC; otherwise
   use the approved quiet 1.8 V buffer/reference.
3. Measure the wiper throughout safe pendulum travel and prove it never exceeds
   the ADC rails.
4. Connect the ADC harness and run `rc_test_adc` or the installed version's
   equivalent diagnostic.
5. Record raw counts at downward, upright, and travel endpoints; determine
   direction, usable electrical range, dead region, stationary noise, and
   repeatability.
6. Determine whether the proposed analog RC network is required from measured
   motor-off and later motor-on spectra; do not select its cutoff blindly.

Save the measurements as a versioned calibration profile rather than embedding
counts in controller source.

## 7. Encoder bring-up

Keep the motor disconnected and rotate the arm by hand:

1. Verify encoder supply voltage and A/B logic levels before connecting E1.
2. Run `rc_test_encoders` or the installed equivalent.
3. Establish positive direction using the architecture's right-hand-rule frame.
4. Measure counts per complete arm revolution; do not assume the STM32 value of
   1040 without verification.
5. Check count continuity, A/B phase, reset behavior, counter width, rollover,
   maximum manual rate, and behavior during cable movement.
6. Verify that disconnecting either encoder channel is detected by the planned
   safety logic or produces a bounded fault response.

## 8. Implement the bounded native hardware service

Before powered motor testing, implement the native C/C++ service described in
the architecture document. It must initially provide only:

- fixed-period acquisition and timestamps;
- ADC, encoder, and battery readings through `librobotcontrol`;
- a disabled-output default;
- bounded, time-limited characterization pulses;
- final duty and slew limiting;
- stale-sample, deadline, arm-range, encoder-rate, and voltage faults;
- signal/exception cleanup;
- watchdog heartbeat; and
- nonblocking telemetry to the canonical experiment log.

Python may configure and observe these tests, but it must not directly own the
motor output. Do not add balance or swing-up control at this stage.

## 9. First powered motor test

Only after Sections 1 through 8 pass:

1. Remove or mechanically secure the pendulum and clear the arm's swept volume.
2. Connect the physical cutoff, watchdog disconnect, fuse, current-limited 2S
   source, and external current measurement.
3. Confirm zero motor voltage/current while the native service is disarmed.
4. Use the installed motor-test utility's help output only to verify channel and
   semantics; perform motion through the bounded native service.
5. Apply a very small, short M1 command in one direction and stop completely.
6. Verify motor direction, encoder direction, bus voltage, current, duty,
   command timeout, COAST/BRAKE behavior, and log timestamps.
7. Repeat in the opposite direction after inspecting the mechanism and driver
   temperature.
8. Trigger each fault deliberately and verify both software response and the
   independent watchdog disconnect.

Never perform a prolonged stall-current test. The motor's estimated stall
current remains above the Blue connector and continuous driver ratings.

## 10. Characterization and model update

Using conservative bounded tests, identify or bound:

- armature resistance, back-EMF/torque constant, and effective gear ratio;
- no-load speed versus bus voltage;
- driver voltage drop and supply resistance;
- effective arm inertia, viscous/Coulomb friction, and backlash;
- coast and brake response;
- pendulum damping and coupled response; and
- timing latency, jitter, and worst-case execution time under load.

Update the characterized plant profile and rerun all simulator regression,
disturbance, LQR, saturation, and uncertainty tests before closed-loop motion.

## 11. Closed-loop bring-up gates

The next stage may begin only when a versioned acceptance profile gives numeric
limits for travel, speed, current, temperature, ADC validity, encoder rate,
battery voltage, duty, pulse duration, loop jitter, missed deadlines, and fault
response time.

Proceed in this order:

1. Deploy the parity-tested native estimator and safety state machine with
   control output disabled.
2. Exercise replay and every fault path.
3. Test the LQR stabilizer from a manually supported near-upright position at
   reduced authority.
4. Compare every response with the corresponding simulation and update the
   model before increasing authority.
5. Test low-energy swing motion without capture.
6. Enable hysteretic capture only after its angle, rate, arm, current, and dwell
   conditions have been validated.
7. Introduce added weights one approved profile at a time, rerunning simulation
   and safety acceptance for each configuration.

Successful software execution or simulation is not evidence that the mechanism
is safe. Keep an operator at the physical cutoff during all initial motion.
