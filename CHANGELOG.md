# Changelog

All notable changes to the STM32H755 CNC firmware are documented in this file.
The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/)
and this project adheres to [Semantic Versioning](https://semver.org/).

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

[1.4.0]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.4.0
[1.3.0]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.3.0
[1.1.1]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.1.1
[1.1.0]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.1.0
[1.0.0]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.0.0
