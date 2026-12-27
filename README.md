# pid-invertedpendulum

> [!IMPORTANT]
> This repository is a BeagleBone Blue simulator and controller project that is
> still in the design phase. No controller has yet been successfully run on the
> physical pendulum. See the
> [simulator and controller architecture](docs/SIMULATOR_AND_CONTROLLER_ARCHITECTURE.md)
> for the system design, the [implementation plan](docs/IMPLEMENTATION_PLAN.md)
> for staged delivery, the
> [characterization plan](docs/CHARACTERIZATION_PLAN.md) for the authoritative
> measurement ledger, the
> [model identification and learning plan](docs/MODEL_IDENTIFICATION_AND_LEARNING_PLAN.md)
> for the physical-model, predictive-control, offline-compute, and learning
> strategy, and the [bring-up guide](docs/BRINGUP.md) before any powered test.

Coordinated modeling and compute work follows the lightweight
[development policies](docs/development/README.md), using the reusable
[sprint](docs/templates/SPRINT_TEMPLATE.md),
[workstream](docs/templates/WORKSTREAM_TEMPLATE.md), and
[experiment](docs/templates/EXPERIMENT_SPEC_TEMPLATE.md) templates.

Large experimental artifacts use the documented
[DVC data-storage workflow](docs/DATA_STORAGE_AND_DVC.md). Git stores manifests,
schemas, annotations, and DVC pointers; a private DVC remote stores immutable data
bytes. Source-only checks do not require downloading physical measurements.

## Repository provenance

This project was derived from
[playfultechnology/pid-invertedpendulum](https://github.com/playfultechnology/pid-invertedpendulum).
That repository supplied the vendor archive, reverse-engineering notes, and
STM32-oriented project history. The unmodified vendor material and former STM32
working tree are preserved on the `original-STM32` branch. `main` is the
independent BeagleBone Blue simulator/controller project.

This repository contains code to accompany an "Inverted Pendulum" based on an STM32F103C8 controller I bought on AliExpress.

- :heavy_check_mark: The product was described as being provided with source code
- :x: It was not
- :heavy_check_mark: After contacting the seller a few times, they did email me a download
- :x: The download was a zip archive consisting of a load of various projects, unsorted files, and various directories, in Chinese
- :heavy_check_mark: I was able to work out which sections of the download related to the STM32 source code running on the device
- :x: I'm not that familiar with STM32 project structure
- :heavy_check_mark: The code was commented
- :x: The comments were in Chinese
- :heavy_check_mark: Google Translate exists! And I know some Chinese programmers
- :x: Even when translated, the comments weren't always accurate  

So, I basically ending up having to reverse-engineer the source code from a combination of how the product actually behaved, what the product description said it should do, what the translated Chinese comments said it did, and what the code actually did. And this repository is the result.

## Hardware
The same pendulum (and other similar PID control robots) is available from various sellers: I purchased from "HansaRobot" but the packaging was labelled as "Wheeltec", while the source code was commented as "MiniBalance". I'm not sure if these are all the same company, whether they are distributors, or clones of each other, but I'm fairly sure the hardware is identical and looks like this.
<img src="images/Inverted_pendulum.jpg">

| Controller Top Layer | Controller Bottom Layer |
| --- | --- |
| <img src="images/Top_board.jpg" height="200"> | <img src="images/Bottom_board.jpg" width="200"> |


### Controller MCU marking

The controller pictured above is marked `STM32F103C8T6`. The archived CubeMX
and Keil projects also target an STM32F103C8-class device. Until debugger
identification and a hardware inspection are completed, treat only the official
64 KiB flash and 20 KiB SRAM as available. Do not infer fabrication date,
authenticity, additional flash, or USB connector routing from the secondary
package codes alone.

If the legacy STM32 controller is investigated, connect through SWD with an
ST-Link-compatible probe, record the reported device ID and flash size, and save
a complete flash backup before erasing it. The BeagleBone Blue design does not
depend on reusing or reprogramming this controller board.

The rotational pendulum components used are:
 - [WDD35D4-5K Angular Encoder](https://www.ebay.co.uk/itm/263908784245)
 - [MG513P2012V Motor](https://www.aliexpress.com/item/4000996252848.html)

The hardware cables use female JST-XH-compatible connectors: three positions
for the pendulum angle sensor and six positions for the motor/encoder assembly.

### Hardware Pin Mapping

The signal assignments below were extracted from the vendor source, pin notes,
CubeMX configuration, and controller-board silkscreen preserved on the
`original-STM32` branch. The physical JST cavity order is not documented by the
vendor and must be verified before power is applied.

#### 3-pin pendulum angle sensor

The WDD35D4-5K is used as a potentiometric angle sensor.

| Signal | Controller connection |
| --- | --- |
| Sensor supply | 3.3 V |
| Angle/wiper signal | PA3 / ADC1_IN3 |
| Ground | GND |

Do not power the potentiometer from 5 V when its wiper is connected directly
to the STM32 ADC. Supplying it from 3.3 V ensures that the ADC input remains
within the MCU supply rails.

For BeagleBone Blue, the installed sensor is excited from the 1.8 V ADC rail
and its wiper is connected to AI0. Bench testing verified the full 0--4095 ADC
range. The potentiometer wiper floats over its resistive-track gap, producing
apparently random full-range counts rather than a clean 0/4095 transition.

After mechanically indexing that gap before downward, the measured cardinal
readings were:

| Pendulum position | AI0 raw count |
| --- | ---: |
| Down, 6 o'clock | 3933 |
| 9 o'clock | 2855 |
| Upright, 12 o'clock | 1806 |
| 3 o'clock | 746 |

A least-squares fit gives `count = 3926.5 - 11.7889 * angle_deg`, where zero
degrees is downward and positive angle follows the tested 6-to-9-to-12-to-3
direction. Fit residuals at the four cardinal positions are within 11 counts,
or approximately one degree. The implied valid electrical span is 347.361
degrees and the invalid gap is 12.639 degrees wide, centered approximately
20.613 degrees before downward. The physical frame/viewpoint still must be
recorded before assigning this tested direction to the final controller sign.

#### 6-pin motor and encoder assembly

<img src="images/mg513p2012v-encoder-board.jpg" width="800"
alt="MG513P2012V motor encoder circuit board">

The installed encoder board is visibly a magnetic/Hall design rather than an
optical encoder. The photograph shows two discrete three-lead sensors adjacent
to the rotating magnet, two resistors marked `1301` (1.30 kohm), and a local
decoupling capacitor `C1`. No regulator or logic-level translator is visible
on this face of the board. The Chinese silkscreen identifies motor positive
and negative, encoder ground and supply, and encoder A/B connections. The
sensor IC markings remain unreadable, so the exact sensor type is unknown.

An MG513P20 supplier specifies a 3.3--5 V Hall encoder for this motor family:
[MG513P20 encoder specification](https://s2ins.com/product/dc-gear-motor-encoder-hall-260ppr-37mm-549rpm-mg513-dc12v-shaft-6mm-pid/).
Bench testing subsequently confirmed that this installed encoder operates from
3.3 V and that both channels switch between valid logic states as the arm is
turned. Supply current was below the bench supply's useful display resolution.
With power removed, both channel A-to-supply and channel B-to-supply resistance
measured approximately 10 kohm. This symmetry supports the signal
identification, but also shows that the visible `1301` components are not
simple 1.30 kohm pull-ups measurable directly between each output and supply.

The following cavity order is now confirmed by the board silkscreen,
continuity/resistance measurements, and powered encoder testing. Numbering is
from top to bottom **as the board-side connector appears in the photograph
above**. The mating cable appears mirrored when viewed into its contact face.

| Board cavity | Confirmed signal |
| ---: | --- |
| 1 | Motor + |
| 2 | Encoder ground |
| 3 | Encoder B |
| 4 | Encoder A |
| 5 | Encoder supply; verified at 3.3 V |
| 6 | Motor - |

Channel names follow the PCB silkscreen. The encoder count sign for each arm
direction still depends on the controller mapping and must be established
during encoder characterization.

On BeagleBone Blue, connector E1 was verified to drive the `eQEP0` counter.
Manual rotation produced increasing counts clockwise and decreasing counts
counterclockwise using the test viewpoint. A 10-revolution measurement produced
10794 counts, so **1080 counts per arm revolution** is the rounded working
calibration. A later 22677-count trial had an ambiguous manual turn count and
was excluded from the scale calculation. Controller coordinate sign and the
physical viewing reference must still be recorded together before powered use.

Powered M1 characterization established **motor polarity `s_m = -1`** relative
to that encoder convention: a `+0.15` duty command for 250 ms produced a
`-35`-count change (approximately -11.7 degrees). The run completed without a
fault at approximately 7.75 V battery voltage. This records the installed
wiring polarity; software must apply `s_m = -1` (or the motor leads must be
reversed) before treating positive controller torque as positive arm motion.

| Signal | Controller or motor-driver connection |
| --- | --- |
| Encoder supply | 5 V on the legacy STM32 controller; verified functional at 3.3 V for the Blue |
| Encoder ground | GND |
| Encoder channel A | PB6 / TIM4_CH1 |
| Encoder channel B | PB7 / TIM4_CH2 |
| Motor lead 1 | TB6612FNG B01 |
| Motor lead 2 | TB6612FNG B02 |

The STM32 controls channel B of the TB6612FNG motor driver as follows:

| STM32 signal | TB6612FNG signal | Purpose |
| --- | --- | --- |
| PB1 / TIM3_CH4 | PWMB | Motor PWM |
| PB12 | BIN2 | Motor direction |
| PB13 | BIN1 | Motor direction |
| 5 V | STBY | Driver enable on the original lower board |
| GND | GND | Common reference |

#### Measured motor resistance and steady-speed operation

Repeated resistance measurements between motor cavities 1 and 6, with the arm
moved between readings to sample different commutator positions, ranged from
**3.7 to 4.2 ohm**. The midpoint, **3.95 ohm**, is the present nominal winding
resistance. The spread includes winding/commutator/brush variation and meter
uncertainty; it should not be interpreted as temperature dependence alone.
Driver on-resistance is separate and is not included in these direct harness
measurements.

The following steady-speed measurements were made with the arm installed and
the pendulum detached. Voltage and current were read from the bench supply;
arm speed was estimated by timing repeated arm positions in video. Current
fluctuated slightly, so the table reports approximate average display values.

| Applied motor voltage (V) | Supply current (A) | Arm speed (rad/s) | Arm speed (rpm) |
| ---: | ---: | ---: | ---: |
| 1.0 | 0.09 | 3.14 | 30 |
| 1.5 | 0.10 | 5.23 | 50 |
| 2.0 | 0.125 | 6.97 | 67 |
| 2.5 | 0.145 | 8.97 | 86 |
| 3.0 | 0.16 | 11.08 | 106 |

For a steady run, the output-side back-EMF estimate is
`K_e,out = (V - I R_w) / omega`, where `R_w = 3.95 ohm` and `omega` is arm
speed. The five points give approximately 0.21 V s/rad, with the 1 V point
least reliable because friction and current-display resolution are most
significant there. With the currently assumed 20:1 reduction, the corresponding
motor-side estimate is approximately **0.0107 V s/rad**. This agrees closely
with the prior model value of 0.0104 V s/rad.

Under the usual SI motor convention, the provisional motor torque constant is
therefore also approximately **0.0107 N m/A**. An ideal lossless 20:1 gearbox
would imply 0.214 N m/A at the arm shaft, but actual output torque is lower and
remains uncertain because gearbox efficiency and speed-dependent friction have
not yet been measured. These tests support the back-EMF constant; they do not
by themselves identify gearbox efficiency, static friction, or stall torque.

## Calibration
Before use, the system should be calibrated as follows:
 1. Ensure the pendulum is stationary and hanging vertically downward
 2. Loosen the top screw connecting the pendulum to the angular encoder 
 3. Twist the central knob (located in the middle of the three screws) to turn the encoder until the ADC value reported on the OLED screen is between 1010 and 1030 (ideal value is 1024)
 4. Tighten the topmost screw to secure the pendulum to the encoder again

## Method of Operation
There are six buttons on the control unit - two on the top (labelled RESET, USER), two on the front (labelled X, M), and two on the back (labelled +/-), with functions as follows:
 - Press RESET button : Resets to default state
 - Single Click USER button : Start / Stop balancing
 - ( Double Click USER : Reverse Direction Balance according to code, but I can't see how you'd be able to do this)
 - Long Press X : Toggle Auto-Balance Mode
 - Press M : Cycle between selected PID parameter (indicated by Y on the OLED screen)
 - Long Press M : Bring up help text
 - +/- : Increase/decrease selected PID parameter by the corresponding A value

When Auto-Balance is selected, the Blue LED L2 will light up.

The following auto-balance behavior was inferred from the supplied code and
has not yet been verified on this rotary hardware. References in the vendor
code to trolley edges and linear positions appear to have been copied from the
linear-pendulum firmware and must not be treated as confirmed rotary limits.
Starting balancing in this mode will swing the pendulum back and forward until it reaches a point when:
 - the position is not close to the edge
 - the angle is near the balance point
 - the angular velocity is close to 0
When this position is achieved three times consecutively, the code sets PID parameters based on that as the target point. 
 
The pendulum will _stop_ attempting to balance whenever any of the conditions in the Turn_Off() method of BALANCE\CONTROL\control.c method are met:
 - Voltage falls below 700
 - Flag_Stop = 1
 - Angle_Balance differs from balance point by > 500

## Display
OLED readout shows values as follows:
 - B-KP, B-KD: Balance KP, KD PID control values
 - P-KP, P-KD: Position KP, KD PID control values
 - A: Amplitudes, i.e. the amount by which the corresponding PID parameter will be adjusted each time +/- is pressed
 - VOL: Voltage
 - T: Target Position
 - P: Legacy STM32 motor/arm encoder reading; the Blue calibration is 1080 counts per arm revolution
 - ADC: Legacy STM32 display convention reported 0 at left, increasing anti-clockwise toward 4096; it is not the measured Blue AI0 calibration above
 - Note that the selected PID parameter that will be edited by the +/- buttons is indicated by a Y, other parameters have an N
![](images/OLED_output.png)

## Development direction

Development targets the BeagleBone Blue. The planned implementation combines a
deterministic Python simulator with a dependency-light native C++ controller and
a `librobotcontrol` hardware adapter. The same controller contracts will be used
for simulation, replay, and hardware execution.

The repository now includes native Blue bring-up applications, shared control
contracts, and the first deterministic simulator vertical slice. The staged
delivery status and next gates are tracked in the implementation plan.

### Host development with Pixi

[Pixi](https://pixi.sh/) manages the reproducible macOS ARM64 environment for
simulation, controller design, testing, formatting, and host-native builds:

```sh
pixi install
pixi run check
pixi run build-host
```

The host build also creates the pybind11 native-controller extension. Import
`pidpendulum.native_controller` to run the same dependency-light C++ controller
classes inside the Python simulator; this is an adapter, not a second Python
implementation of the control law. The extension is intentionally absent from
Blue builds because the native daemon links the C++ classes directly.

Run the deterministic 200 Hz simulation smoke experiment with:

```sh
pixi run experiment --backend sim \
  --config config/experiments/sim_smoke.yaml \
  --output build/sim-smoke
```

Run the downward-equilibrium sinusoidal-PWM frequency sweep with:

```sh
pixi run frequency-response \
  --config config/analysis/sinusoidal_pwm.yaml \
  --output build/sim-frequency-response
```

This independently excites each configured frequency and duty amplitude from
downward rest. It writes truth and quantized-sensor response, distortion, and
modeled current to CSV/JSON plus response and observability plots. It is a
simulation analysis, not a motor-powered hardware recipe.

Run the inductive acceleration and equal-duty reversal envelope with:

```sh
pixi run reversal-envelope \
  --config config/reversal/acceleration_reversal.yaml \
  --output build/sim-reversal-envelope
```

This simulation compares start, reversal-peak, and RMS current across duty and
unmeasured winding-inductance assumptions. It is deliberately not exposed as a
remote powered-hardware task.

Run the simulation-only energy swing-up evaluation with:

```sh
pixi run swing-up-evaluation \
  --config config/swingup/energy_sweep.yaml \
  --output build/sim-swing-up-evaluation
```

This records capture-window eligibility but has no balance controller or
hardware execution path.

The output contains a versioned manifest and replayable per-control-tick record
stream. Choose a new output directory for each run; the command will not
overwrite an existing bundle.

The committed `pixi.lock` fixes host dependency versions. The generated
`.pixi/` environment is ignored by Git. Pixi is deliberately not used on the
32-bit ARMv7 BeagleBone; the board continues to use the Debian and native tools
documented in `docs/BRINGUP.md`.

Remote tasks expect a PII-free SSH alias named `beaglebone-blue`:

```sshconfig
Host beaglebone-blue
    HostName beaglebone.local
    User <development-user>
    IdentityFile <private-key-path>
```

The alias selects the remote account, and the tasks use that account's
`$HOME/pid-invertedpendulum` checkout. See the
[SSH alias and repository checkout procedure](docs/BRINGUP.md#421-mac-ssh-alias-and-repository-checkout)
for key ownership, cloning, path verification, and private-repository guidance.

With that alias configured, the Mac can drive the reproducible board workflow:

```sh
pixi run remote-build
pixi run remote-test
```

These are convenience wrappers only. CMake, Ninja, and Python commands remain
directly usable on the Blue without Pixi. Simulator-only Python may target the
modern version in `pixi.toml`; board-side supervisor code must remain compatible
with the image's Python 3.7 until that image changes.

## Historical STM32 development notes

The following notes describe the vendor software preserved on the
`original-STM32` branch; they are not the toolchain for `main`.

### Using Keil
The source code comes supplied as a Keil project, so to compile and upload the supplied code to the board, you will need:
- The [Keil MDK and uVision IDE](https://www.keil.com/demo/eval/arm.htm) - you will need to register with an email address to access the download (current v5.36, 912Mb)
- [ST-Link](https://www.ebay.co.uk/itm/313809775705) - a USB dongle that acts as a debugger and uploader to the STM32 board
- The [ST-Link Driver](https://www.st.com/content/st_com/en/products/development-tools/software-development-tools/stm32-software-development-tools/stm32-utilities/stsw-link009.html#get-software) for the above (current v.2.0.2, 5Mb)

### Using STMCube
Keil has a limitation of 32kB in the free version. If you want to adapt the supplied source code or create your own STM32 projects without this restriction, you may prefer to use an alternative IDE instead.
- [STMCube32IDE](https://www.st.com/en/development-tools/stm32cubeide.html) is the completely free, "official" IDE from ST. It has all the same functionality as Keil, but uses a slightly different project structure and settings, so you can't just directly port the Keil project across (I tried but have been unsuccessful so far).
- STMCube32IDE has an inbuilt option to automatically upload to the STM32 board after compilation but, for some reason, it wouldn't work for me. So after compiling, I manually uploaded the .hex file using [STMCube32Programmer](https://www.st.com/en/development-tools/stm32cubeprog.html) instead.
- You may also want to download [STM32CubeMx](https://www.st.com/en/development-tools/stm32cubemx.html#overview) which is a sort of wizard/template configuration tool. You tell it the particular STM32 board you're targetting and the peripherals you want to use, and it will create a basic template project that you can load in uVision, and already has the necessary boilerplate configuration code. Again, you need to register with an email address to access the download link (current v6.4, 345Mb)

A few additional notes on using STMCube:
- We need to be able to reference the .h header files from the .c source code files (i.e so that the lines #include "mylibrary.h" can find mylibrary.h). To do that, right click on folders in the Project Explorer and select _Add/Remove Include Paths_ for any folder that contains an .h file
- We also need to tell the linker where to find the compiled source code files. To do *that*, go
_Project -> Properties -> C/C++ General -> Paths and Symbols -> Source Location_ to add any folders containing source files Apply and Close (note that you do not need to go into child folders - top level folder is sufficient).
- It seems that a lot of the source code makes use of "non-standard" datatype aliases. i.e. u8, u16 instead of uint8_t and unit16_t. I do see typedefs for them in one of the include files, but that's one of the includes that's giving me errors..... I'm not sure what value they have compared to using C standard types - is that a Keil thing perhaps?
- To compile the .hex file that can be uploaded to the board with STMVube32Programmer, go _Project -> Properties -> C/C++ Build -> Settings -> MCU Post Build Outputs_ Check "Convert to Intel Hex file"


## Historical STM32 code structure
 - The main() program loop is contained in USER\Minibalance.c, but you'll find it quite sparse - it begins by initialising all the hardware and then enters an infinite while() loop whose only function appears to be to update the display.
 - The reason is that the control loop is actually contained in the TIM1_UP_IRQHandler() function defined in BALANCE\CONTROL\control.c, which is an interrupt service routine called every 5ms.
 - Input functionality is defined in the Key() method of BALANCE\CONTROL\control.c
 - Some additional input functions are defined in the EXTI15_10_IRQHandler() method contained in HARDWARE\EXTI\exti.c 
 - OLED display is defined in BALANCE\show\show.c
