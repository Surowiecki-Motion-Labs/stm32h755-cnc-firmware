# Changelog

All notable changes to the STM32H755 CNC firmware are documented in this file.
The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/)
and this project adheres to [Semantic Versioning](https://semver.org/).

## [1.6.4] - 2026-12-18

### Fixed
- CM7 rejected lines no longer pollute modal validation state: `motion_cmd_build_arc()` updates
  the feed before geometry validation and `app_process_line_with_state()` did not roll back
  state on build errors. An invalid arc with `F9999` (`ERR:BUILD`) left `feed=9999` in
  `add_state`, so a following feed-less `ADD:G1 X1000;` passed validation and failed at
  runtime with `ERR:NO_FEED`/`STATUS:ERROR`. Build errors now restore the pre-build state
  snapshot (arcs, linear and G28/modal lines), keeping validation and execution consistent.
  Found by simulator `test_sim_stress` round 4 (PR #31).
- Host test `test_app_cm7` extended (`failed_add_line_does_not_pollute_validation_state`).

## [1.6.3] - 2026-12-18

### Fixed
- CM7 modal position after `G28` homing: `build_home()` did not reset the CM7 modal
  coordinates for homed axes, while CM4 homing resets the axis position to the home
  offsets (0). After moving to X=1000 um, `G28; G91; G1 X500` executed 1920 steps
  (1500 um) instead of 640 steps (500 um); subsequent arcs were affected the same way.
  `build_home()` now applies `X/Y/Z_HOME_OFFSET_UM` to all axes (`G28;`) or the selected
  axes (`G28 X/Y/Z`) in the modal state (both validation and execution). Found by
  simulator `test_sim_stress` round 3 (PR #29).
- Host test `test_motion_cmd_builder` extended for `G28;` / `G28 Y;` followed by
  incremental moves.

## [1.6.2] - 2026-12-18

### Fixed
- CM7 program completion with trailing modal lines: a program ending with a non-IPC
  modal line after motion (e.g. `G1 X10000 F600;` then `G90;`) reported `STATUS:IDLE`
  while the move was still executing (`BUSY=1`). The last modal line now waits for
  `busy == 0` with `program_end_pending` before the program becomes `IDLE`, so
  `STATUS` stays `RUNNING` with consistent `INDEX`/`COUNT` until motion completes.
  Found by simulator `test_sim_stress` round 2 (PR #27).
- Host test `test_app_cm7` extended for trailing modal line completion.

## [1.6.1] - 2026-12-18

### Fixed
- CM7 arc validation for streaming programs: the first `ADD` of a new program now
  anchors the validation shadow state at the live machine position, and `add_state`
  is preserved across `RUN` so `G2`/`G3` lines appended while the program is running
  (HMI refill after the 32-line buffer drains) are validated against the logical end
  of the queued program (position, G90/G91 modal state, modal feed). Previously such
  valid arcs were rejected with `ERR:BUILD`. Found by simulator `test_sim_stress`
  (PR #25).
- CM7 control commands no longer race with an in-flight IPC command/ACK. `PAUSE`,
  `RESUME`, `STOP`, `FOVR` and `SOVR` are deferred and delivered by `app_run()` once
  the mailbox/ACK is free; `HOLD` waits for the pending ACK and stops arc dispatch
  between chords, `STOP` supersedes queued controls and resets local state immediately
  (previous code could answer `ERR:STATE` and leave the program stuck mid-arc or
  reject STOP at a chord-dispatch boundary while motion continued).
- Host test `test_app_cm7` extended for live/queued arc validation, deferred
  pause/resume and STOP/FOVR with a busy mailbox.

## [1.6.0] - 2026-12-18

### Added
- G2/G3 XY arcs (#43): parser accepts `G2` (CW) / `G3` (CCW) with `I`/`J` center
  offsets (in the same units as X/Y, relative to the start point); zero/missing I/J,
  Z/S/axis-select and duplicate parameters are rejected. `gcode_arc.c` (CM7) plans an
  arc as up to `ARC_MAX_SEGMENTS` (128) linear chords within
  `ARC_CHORD_TOLERANCE_STEPS` (1 step), supports G90/G91 and full circles (endpoint
  equals start), ends exactly at the programmed endpoint and scales each chord feed by
  `major_steps / chord_length` for constant tangential speed; radius mismatch (or
  missing feed) reports a build error. `motion_cmd_build_arc()` updates the modal
  position and the CM7 app dispatches chords sequentially through pipelined IPC
  (`IPC_ACK_BUSY` retries the same chord, busy drain only on the final program line,
  manual `GC:G2/G3` supported in the background).
- Jerk-limited S-curve motion profile (#44): `PLANNER_MAX_JERK_MM_S3 = 1e9 mm/s^3`
  and `planner_jerk_steps_s3()`. Stepgen slews the signed acceleration command within
  `J * dt`, ramps acceleration down to zero at cruise and exit speeds, starts braking
  from the jerk-limited stopping distance and releases deceleration smoothly before
  the exit/junction speed; feed override deceleration uses the same slew/release path.
- Safety fault source bitmask and debouncing (#42): `RTSTATUS` reports
  `ALARM`, `ESTOP` and `FLT` (bit0 E-stop, bit1..3 ALARM X/Y/Z, bit4..6 LIMIT X/Y/Z,
  bit7 homing); inputs are debounced with `SAFETY_DEBOUNCE_SAMPLES = 3`;
  `safety_reset()` clears physical faults only after debounced release and always
  clears event-latched LIMIT/HOMING bits.
- Two-stage physical homing (#42): fast seek `12800 steps/s` -> coarse back-off
  `320 steps` at `6400 steps/s` -> slow re-seek `1600 steps/s` -> final back-off
  `64 steps`, travel limit `HOMING_MAX_TRAVEL_STEPS = 128000`.
- Host tests extended for FLT/debounce/two-stage homing, arc parsing/planning
  (quarter/half/full circle, G91, feed scaling, errors) and jerk-limited S-curve
  ramp (start from zero acceleration, cruise, smooth deceleration, acceleration
  bounds); 18 suites total.

### Changed
- Stepgen ramp replaces the trapezoidal profile with the S-curve profile while
  keeping lookahead/junction speeds, per-axis speed limits and override behaviour.
- `docs/HARDWARE_BRINGUP.md` updated for `FLT`, debounce samples and two-stage homing.

## [1.4.0] - 2026-12-18

### Added
- Physical safety inputs (#12): X/Y/Z limit/home switches (PE0–PE2), E-stop (PE3),
  driver ALARM inputs X/Y/Z (PE4–PE6) with pull-ups; `safety_run()` latches E-stop and
  driver alarms, `safety_reset()` clears them only when inputs are inactive,
  `safety_get_limit()` exposes limit pins.
- Physical homing (#12): seek in negative direction to the limit switch
  (`HOMING_FEED_STEPS_S = 6400`), stop, coordinate reset, back-off
  `HOMING_BACKOFF_STEPS = 320` and release check; sequential selected-axis homing;
  timeout `HOMING_MAX_TRAVEL_STEPS = 128000` raises an alarm; `homing_abort()`.
- Spindle hardware interface (#13): TIM3_CH1 PWM on PA6 (1 kHz, 0–10 V converter),
  DIR on PE14, relay/ENA on PE15; duty mapped linearly from effective RPM
  (0..SPINDLE_RPM_MAX -> 0..1000 ‰); `RTSTATUS` reports `SPWM` and `SENA`.
- Host tests: `test_safety`, physical `test_homing`, stepgen limit-guard tests,
  spindle hardware mapping, `test_rt_status`/`test_ipc` fields (18 suites total).
- `docs/HARDWARE_BRINGUP.md` — pin map, safety/electrical checks and acceptance tests.

### Changed
- Stepgen rejects motion into an active limit switch and trips an alarm (stopping timers
  and disabling ENA) if the switch is hit mid-move; moving away stays allowed;
  `sg_stop_keep_enable()` supports homing back-off.
- CM4 application samples safety inputs at the start of each loop, stops the segment
  queue/stepgen/homing/spindle on fault and rejects spindle start while faulted;
  `STOP` resets latched faults after inputs are released.
- CM7 application puts the running program into `ERROR` when CM4 reports E-stop/alarm.
- HAL stubs/simulator model `HAL_GPIO_ReadPin`, TIM3 PWM compare and safety inputs.

## [1.3.0] - 2026-12-18

### Added
- Pipelined segment execution (#29): CM4 motion queue (`SEGMENT_QUEUE_LEN = 8`) with
  `m_exec_submit()` (STARTED / QUEUED / FULL), back-to-back queued execution and queue
  flush on STOP; new `IPC_ACK_BUSY` result with a CM7 `APP_WAIT_RETRY` phase (modal state
  is undone and the same line is retried when a queue slot frees up); CM7 non-final motion
  lines advance right after ACK without waiting for the busy cycle; `RTSTATUS` reports
  `QF`/`QL` (free/queued segments).
- Motion planner (#31): `motion_planner` module with trapezoidal acceleration/deceleration
  ramps in stepgen, per-axis speed limits (X/Y 500k, Z 200k steps/s), feed override scaling
  without jumps, GRBL-style junction deviation speed (10 um) and backward-pass lookahead
  over the CM4 queue; `sg_start_planned()`, `sg_set_exit_speed()`, `m_exec_set_f_override()`.
- Non-blocking USB TX ring (`usb_tx`, 512 B) drained from the main loop with a staging
  buffer while the CDC IN endpoint is idle (#32); removes the `usb_send_text()` busy-wait.
- Host tests: `test_motion_exec`, `test_motion_planner`, `test_usb_tx` (17 suites total).

### Changed
- Stepgen: conditional DIR setup (#30) - queued segments in the same direction start
  immediately without the 2 ms DIR setup gap; direction changes still wait for DIR setup.
- Streaming performance: 100+ lines/s targets met in the simulator after #29/#30/#31
  (969.7 / 103.2 / 198.8 / 100.3 / 197.5 lines/s); `PLANNER_MAX_ACCEL_MM_S2 = 200000`
  default keeps 1 mm @ F6000 streaming at >= 100 lines/s (configurable per machine).
- `CM7/app`: feed override commands are routed through the planner (queued segment limits
  and junction speeds are re-planned).

## [1.1.1] - 2026-12-17

### Fixed
- CM4 stepgen: the final STEP pulse of a segment was cut short (STEP forced low in the same
  TIM1 tick by `stepgen_finish_segment()`, < 1 us instead of 10 us) which could make the
  stepper driver miss the last step of every move. The segment now completes in the TIM2
  pulse-finished callback, so the last pulse keeps the full `STEP_PULSE_WIDTH_US` width.
  Found by the host simulator (`cnc-firmware-simulator`) measuring STEP pulse widths.

## [1.1.0] - 2026-12-17

### Added
- Host unit test suite (CMake/CTest) with fake HAL: `machine_state`, `gcode_parser`,
  `motion_cmd_builder`, `program_manager`, `axis`, `spindle`, `stepgen`, `rt_status`,
  `homing`, `cm4_irq`, `ipc`, `app_cm7`, `usb_rx`, `version` (`tests/`).
- `scripts/build_arm.sh` - command-line CM7/CM4 build with `arm-none-eabi-gcc`.
- GitHub Actions workflow `CI`: host tests + ARM builds for both cores.
- IPC command handshake: `cmd_id` / `ack_id` / `ack_result` with ACK/NACK and seqlock
  (`status_seq`) for a consistent RT status snapshot (`ipc_cm7_read_status()`).
- `usb_rx` lock-free RX ring buffer: USB ISR only queues bytes, `usb_cdc_poll()` parses
  complete lines in the main loop (multiple lines per packet supported).
- Firmware version (`version.h`): `VER;` command and `VER=...` field in `RTSTATUS;`.
- Explicit wait phases in the CM7 program runner (`WAIT_ACK -> WAIT_BUSY_ON -> WAIT_BUSY_OFF`).

### Fixed
- CM4 hung on the first STEP pulse: added missing `TIM2_IRQHandler` dispatching to
  `HAL_TIM_IRQHandler(&htim2)` (+ NVIC entry in `.ioc`).
- Step timer base mismatch: TIM1/TIM2 prescaler 63 gives an exact 1 MHz tick (was 64 MHz / 240
  = 266.67 kHz, feeds 3.75x too slow, ~37.5 us STEP pulses); ARR period rounded and clamped
  to a minimum of 2 ticks.
- `G28` inside a buffered program hung forever: homing keeps `busy` visible for one control
  cycle before clearing it, so CM7 observes the 1 -> 0 edge.
- `sg_start()`/`sg_resume()` no longer block the CM4 loop with `HAL_Delay(500)`/`HAL_Delay(2)`;
  enable settle and DIR setup are staged across control cycles.
- Program state machine: `STOP` is allowed in every state (also IDLE), resets to IDLE and
  clears the buffer; `ERROR` can be left with `STOP` or `CLEAR`; `ADD` is rejected in ERROR.
- Rejected IPC commands (busy/alarm/zero move) now NACK and put the program into ERROR instead
  of leaving CM7 waiting forever.
- Cleaned stale/absolute include paths in CubeIDE `.cproject` files; simplified header includes.

## [1.0.0] - 2026-09-17

### Added
- Initial prototype baseline (engineering thesis): dual-core STM32H755 firmware with CM7
  (USB CDC text protocol, G-code parser, 32-line program buffer, IPC mailbox) and CM4
  (STEP/DIR generator on TIM1/TIM2, logical homing, spindle and RT status).

[1.6.4]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.6.4
[1.6.3]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.6.3
[1.6.2]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.6.2
[1.6.1]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.6.1
[1.6.0]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.6.0
[1.4.0]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.4.0
[1.3.0]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.3.0
[1.1.1]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.1.1
[1.1.0]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.1.0
[1.0.0]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.0.0
