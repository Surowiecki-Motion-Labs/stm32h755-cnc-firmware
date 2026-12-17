# Changelog

All notable changes to the STM32H755 CNC firmware are documented in this file.
The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/)
and this project adheres to [Semantic Versioning](https://semver.org/).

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

[1.1.1]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.1.1
[1.1.0]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.1.0
[1.0.0]: https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware/releases/tag/v1.0.0
