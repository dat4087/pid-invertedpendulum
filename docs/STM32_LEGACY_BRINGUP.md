# Legacy STM32 rotary pendulum bring-up reference

This procedure applies only if the archived STM32F103C8T6 rotary HAL reference
is intentionally revived. The production direction is BeagleBone Blue. The
reference project is:

`source/2.旋转倒立摆STM32源码 (Rotating)/3.WHEELTEC 旋转倒立摆源码（HAL库版本）`

Do not edit the archived copy directly. Create a focused working port with a
reproducible build and review its changes independently.

The firmware has not yet been built or validated on this hardware. Do not
enable motor output until every diagnostic step below passes.

## 1. Inspect and identify the board

1. Photograph both sides of the controller and all cable orientations.
2. Confirm that the MCU marking is STM32F103C8T6.
3. With power disconnected, trace or continuity-test motor, encoder, SWD,
   supply, and ground connections against `download/pins.txt` and the archived
   rotary HAL `WHEELTEC.ioc` identified above.
4. Check supply polarity and voltage before connecting the controller.

Do not rely on undocumented extra flash or USB routing. Any revived STM32 port
must assume only the specified 64 KiB flash and 20 KiB SRAM.

## 2. Establish debugger access

Connect only power, ground, SWDIO, SWCLK, and optionally NRST. In
STM32CubeProgrammer:

1. Connect at a low SWD frequency.
2. Record the reported device ID and flash size.
3. Read and save a complete flash backup before erasing or programming.
4. Confirm that reconnect and reset work reliably.

## 3. Add a motor-output safety gate before building

The archived vendor firmware does **not** contain the safety gate that existed
in the discarded working copy. Before compiling a revived port, add a build-time
`MOTOR_OUTPUT_ENABLED` option that defaults to `0`. `Set_Pwm()` must ignore its
argument in that mode, write zero PWM, and drive both direction outputs low.
Add an automated or debugger-assisted test proving this behavior before
connecting motor power.

Verify the following independently:

- OLED initialization and refresh
- button inputs
- pendulum ADC range and direction
- motor encoder count and direction, turning the mechanism by hand
- supply-voltage reading
- 5 ms control timer cadence
- stop-state behavior after reset and invalid sensor input

Record measured values rather than copying limits from another firmware
variant.

## 4. First motor test

Only after the diagnostic checks pass:

1. Mechanically remove or secure the pendulum arm.
2. Use a current-limited bench supply and provide an accessible power cutoff.
3. Temporarily enable motor output and command a small, fixed PWM in each
   direction; do not start the balance controller.
4. Verify PWM polarity, direction pins, encoder direction, current, and stop
   behavior.
5. Return the port's `MOTOR_OUTPUT_ENABLED` option to `0` after the test.

## 5. Control test

Before attempting balance, document and review:

- upright ADC center (`ZHONGZHI`)
- acceptable angle window
- encoder counts per arm revolution
- maximum safe encoder rate
- PWM ceiling
- supply undervoltage threshold
- controller sample periods and gains

Enable the controller initially with reduced PWM and an operator at the power
cutoff. A successful build is not evidence that these constants match the
physical machine.
