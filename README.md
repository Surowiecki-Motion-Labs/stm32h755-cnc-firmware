# SMS CNC Control System - STM32H755 Firmware

Firmware for **SMS CNC Control System**, a prototype CNC controller developed under **Surowiecki Motion Labs** and based on the dual-core STM32H755 microcontroller.
The project separates high-level command handling from real-time motion execution:

- Cortex-M7 handles USB CDC communication, text commands, G-code parsing, program buffering, modal machine state and IPC command generation.
- Cortex-M4 executes motion commands, generates STEP/DIR/ENA signals, updates axis state and publishes real-time status.

## Main Features

- Dual-core STM32H755 architecture.
- USB CDC text protocol visible as a virtual COM port.
- G-code parser for `G0`, `G1`, `G28`, `G90`, `G91`, `M3`, `M4`, `M5`.
- Program buffer for streamed machining programs.
- Shared-memory IPC between Cortex-M7 and Cortex-M4.
- STEP/DIR/ENA generation for three stepper axes.
- Timer-based pulse generation using TIM1 and TIM2.
- Axis configuration through `config.h`, `config_cm7.h` and `config_cm4.h`.
- Real-time status reporting for HMI integration.

## Project Structure

```text
CM7/
  app/              high-level application flow
  gcode/            G-code parser
  machine_state/    modal machine state
  motion_cmd/       conversion from parsed G-code to IPC commands
  program_manager/  ring buffer for program lines
  ipc/              Cortex-M7 side of shared-memory IPC
  logger/           diagnostic message buffer
  USB_DEVICE/       USB CDC device layer

CM4/
  app/              command dispatch and runtime loop
  axis/             axis state and unit conversion
  homing/           logical homing
  ipc/              Cortex-M4 side of shared-memory IPC
  motion/           motion execution and STEP/DIR generator
  rt_status/        real-time status model
  safety/           alarm and E-stop state model
  spindle/          logical spindle state
```

## Configuration

The main mechanical parameters are defined in `config.h`:

```c
#define X_DRIVER_PULSES_PER_REV 6400
#define X_TRAVEL_UM_PER_REV     5000
```

With the current setup, one motor revolution equals 6400 driver pulses and 5000 um of linear travel.
This gives 1280 pulses per millimeter.

CM4-specific output logic and timing are configured in `config_cm4.h`, including STEP pulse width, enable polarity and DIR polarity.

## Communication Protocol

The firmware accepts simple ASCII commands over USB CDC:

```text
GC:G1 X10000 F1000;
ADD:G1 X10000 F1000;
RUN;
PAUSE;
RESUME;
STOP;
CLEAR;
STATUS;
RTSTATUS;
VER;
FOVR:100;
SOVR:100;
```

`GC` executes a single G-code line immediately.
`ADD` stores a line in the program buffer.
`RUN` starts buffered program execution.
`STATUS` returns program buffer state.
`RTSTATUS` returns real-time machine state including the firmware version (`VER=1.4.0`),
the CM4 segment queue (`QF` free slots, `QL` queued segments), spindle hardware outputs
(`SPWM` duty permille, `SENA` relay/ENA state) and the fault source bitmask
(`FLT`: bit0 E-stop, bit1..3 driver ALARM X/Y/Z, bit4..6 LIMIT X/Y/Z, bit7 homing).
`VER;` returns `VER:<version>`.
See [CHANGELOG.md](CHANGELOG.md) for the release history.

## Motion Generation

The Cortex-M4 core generates motion from already prepared IPC segments.
TIM1 defines the step timing and TIM2 controls the STEP pulse width.
For multi-axis moves, the step generator selects the major axis and distributes steps on the remaining axes using a Bresenham-like interpolation method.

Segments are queued (`SEGMENT_QUEUE_LEN = 8`) and executed back-to-back.
The motion planner computes jerk-limited S-curve acceleration/deceleration ramps (`PLANNER_MAX_ACCEL_MM_S2`, `PLANNER_MAX_JERK_MM_S3`), scales the feed override smoothly, applies per-axis speed limits and chooses junction speeds with a backward lookahead pass over the queue (GRBL-style junction deviation).
Same-direction queued segments keep a continuous DIR level (no 2 ms DIR setup gap); a direction change still waits for the DIR setup time.

`G2`/`G3` arcs in the XY plane use `I`/`J` center offsets (relative to the start point, in the same units as `X`/`Y`). The CM7 expands each arc into up to `ARC_MAX_SEGMENTS` (128) linear chords within `ARC_CHORD_TOLERANCE_STEPS` (1 step), keeps tangential speed constant by scaling each chord feed with `major_steps / chord_length`, and dispatches the chords through the normal pipelined IPC path. Full circles are supported by repeating the start point (`G2 X.. Y.. I.. J..`).

## Hardware I/O (CM4)

| Function | Pins | Notes |
| --- | --- | --- |
| Stepper STEP/DIR/ENA | PE7 ENA, PE8/9 X, PE10/11 Y, PE12/13 Z | existing STEP/DIR generator, ENA active low |
| X/Y/Z limit/home switches | PE0 / PE1 / PE2 | active low, internal pull-up |
| Emergency stop | PE3 | active low, internal pull-up, latched in firmware |
| Driver ALARM X/Y/Z (CL57Y) | PE4 / PE5 / PE6 | active low, internal pull-up, latched in firmware |
| Spindle PWM 0..10 V | PA6 (TIM3_CH1) | 1 kHz PWM (64 MHz / 64 / 1000), duty 0..100 % of `SPINDLE_RPM_MAX` |
| Spindle DIR | PE14 | high = CW |
| Spindle relay/ENA | PE15 | active high |

Faults are stopped immediately (STEP timers stopped, ENA off, queue cleared, spindle off, homing aborted).
Safety inputs are debounced (`SAFETY_DEBOUNCE_SAMPLES = 3` consecutive samples) and the latched
fault source is reported in `RTSTATUS` as `FLT=<mask>`.
After the physical input is released (and debounced), `STOP;` (CM4 `IPC_CMD_STOP`) clears the latched fault.
Physical homing is two-stage: fast seek (10 mm/s) -> coarse back-off (0.25 mm) -> slow re-seek
(1.25 mm/s) -> final back-off (0.05 mm).
Wiring and polarity macros are configurable in `config_cm4.h` / `CM4/Core/Inc/main.h`.

Hardware bring-up procedure: [docs/HARDWARE_BRINGUP.md](docs/HARDWARE_BRINGUP.md).

## Build

The project is intended to be opened and built with STM32CubeIDE.

Use `cnc_controler_h755.ioc` to inspect CubeMX configuration.
Both Cortex-M7 and Cortex-M4 targets must be built and flashed.

- `CM7/` and `CM4/` are separate STM32CubeIDE projects (multi-core root project `cnc_controler_h755`).
- All include paths in `.cproject` are relative to the repository layout (`../..` = repository root),
  so both projects can be imported into a fresh workspace without absolute/workspace-specific paths.

### Command-line ARM build (CM7 + CM4)

```bash
# requires arm-none-eabi-gcc in PATH (or set ARM_GCC=/path/to/arm-none-eabi-gcc)
bash scripts/build_arm.sh all
# artifacts: build/arm/{cm7,cm4}/firmware.elf|.hex|.bin
```

### Host unit tests

```bash
cmake -S tests -B build/host -DCMAKE_BUILD_TYPE=Debug
cmake --build build/host --parallel
ctest --test-dir build/host --output-on-failure
```

The host suite compiles the real firmware sources (CM7 logic + CM4 modules with a fake HAL)
and is documentation of the expected behaviour; see `tests/README.md`.
GitHub Actions (`.github/workflows/ci.yml`) runs both host tests and the ARM builds for every push/PR.

## Related Repository

This firmware is designed to work with the Qt desktop HMI repository:

[qt-cnc-hmi](https://github.com/Surowiecki-Motion-Labs/qt-cnc-hmi)

## Status

Prototype / engineering project version.
The firmware is suitable as a base for further development of safety inputs, motion planning and hardware integration.
