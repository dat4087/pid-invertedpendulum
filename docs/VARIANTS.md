# Firmware variants

The download contains independent projects rather than selectable build
configurations of one application. They should not be combined casually.

## Rotary projects

| Variant | Framework | Status |
| --- | --- | --- |
| `source/2.../1...` | Direct-register, Keil | Vendor reference only |
| `source/2.../2...` | STM32 Standard Peripheral Library, Keil | Vendor reference only |
| `source/2.../3...` | STM32 HAL/CubeMX, Keil project | Selected reference baseline |
| `source/2.../4...` | Direct-register LQR controller, Keil | Experimental vendor reference |

The selected STM32 reference remains in its original vendor path. Its
`WHEELTEC.ioc` and Keil project both specify STM32F103C8. It is used to extract
pin mappings, timing, calibration conventions, and legacy control behavior for
the BeagleBone Blue simulator/controller. It is not the production target and
has not been rebuilt or validated. Any future investigation starts with
`docs/STM32_LEGACY_BRINGUP.md`, not the production `docs/BRINGUP.md`.

## Other material

- `source/1...` contains linear-pendulum firmware and does not target the
  available rotary mechanism.
- `source/3...` contains additional swing-up experiments.
- `project/` appears to be an incomplete CubeIDE port whose main loop only
  updates the OLED; it is not the maintained controller.
- `download/` contains the original archives and pin documentation.
- `tutorial/` and `images/` are supporting media.

## Preservation rule

Directories under `source/`, `download/`, and `project/` are vendor archive
material and should remain unchanged. New simulator and BeagleBone Blue code
will live in the architecture defined by
`docs/SIMULATOR_AND_CONTROLLER_ARCHITECTURE.md`. If STM32 development is ever
resumed, create a focused port with a reproducible build rather than another
unreviewed copy of the complete vendor tree.
