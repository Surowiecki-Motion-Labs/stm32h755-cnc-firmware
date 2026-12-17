# Firmware host tests & build checks

Ten katalog zawiera testy jednostkowe logiki firmware uruchamiane na PC (host),
oraz jest miejscem na wspólną infrastrukturę testową.

## Testy hostowe (CMake + CTest)

Wymagania: CMake >= 3.16, kompilator C (GCC/Clang/MSVC), CTest.

```bash
cmake -S tests -B build/host -DCMAKE_BUILD_TYPE=Debug
cmake --build build/host --parallel
ctest --test-dir build/host --output-on-failure
```

Testy kompilują **prawdziwe pliki źródłowe** firmware'u z katalogów `CM7/` i `CM4/`
na kompilator hosta. Moduły zależne od HAL (np. `stepgen.c`) linkują się z
atrapą HAL w `tests/host/stubs/stm32h7xx_hal.h` + `tests/host/mock_hal.c`,
która rejestruje wywołania (piny GPIO, rejestry ARR timerów, przerwania).

### Zakres testów

| Suita | Moduł | Źródła |
| --- | --- | --- |
| `test_machine_state` | stan modalny M7 | `CM7/machine_state` |
| `test_gcode_parser` | parser G-code | `CM7/gcode` |
| `test_motion_cmd_builder` | builder komend IPC | `CM7/motion_cmd`, `CM7/machine_state`, `CM7/gcode` |
| `test_program_manager` | bufor programu / stany | `CM7/program_manager` |
| `test_axis` | osie, przeliczenia jednostek | `CM4/axis` |
| `test_spindle` | logika wrzeciona | `CM4/spindle` |
| `test_stepgen` | generator STEP (Bresenham, override, hold/resume) | `CM4/motion`, `CM4/axis`, `CM4/safety` |
| `test_rt_status` | model statusu RT | `CM4/rt_status` (+ zależności) |
| `test_homing` | logiczne bazowanie (busy 1→0) | `CM4/homing`, `CM4/axis`, `CM4/safety` |
| `test_cm4_irq` | wektory przerwań CM4 → HAL | `CM4/Core/Src/stm32h7xx_it.c` |
| `test_ipc` | handshake IPC (cmd_id/ack) | `CM7/ipc`, `CM4/ipc`, `CM7/logger` |
| `test_app_cm7` | przepływ programu CM7 z symulowanym CM4 | `CM7/app`, `CM7/program_manager`, `CM7/motion_cmd`, `CM7/gcode`, `CM7/machine_state`, `CM7/ipc`, `CM4/ipc`, `CM7/logger` |
| `test_usb_rx` | ring bufora odbioru USB (wiele linii w pakiecie) | `CM7/USB_DEVICE/App/usb_rx.c` |

### Dodawanie testów

Nowy plik `tests/host/test_xxx.c` z `main()` kończącym się `return test_summary("xxx");`
(dostępne makra: `RUN_TEST`, `CHECK`, `CHECK_EQ` z `tests/host/test_util.h`).
Rejestracja w `tests/CMakeLists.txt` przez `add_host_test(test_xxx ...)`.

## Build ARM (CM7 + CM4) lokalnie i w CI

Skrypt `scripts/build_arm.sh` kompiluje firmware dla obu rdzeni przy pomocy
`arm-none-eabi-gcc` i linker scriptów z `CM7/` i `CM4/`.
Wyniki trafiają do `build/arm/{cm7,cm4}/` (`firmware.elf/.hex/.bin/.map`).

```bash
# wymaga arm-none-eabi-gcc w PATH (np. z STM32CubeIDE lub apt: gcc-arm-none-eabi)
bash scripts/build_arm.sh all

# albo ze wskazaniem kompilatora (np. toolchain z STM32CubeIDE):
ARM_GCC=/sciezka/do/arm-none-eabi-gcc bash scripts/build_arm.sh all
```

Skrypt jest używany przez GitHub Actions (`.github/workflows/ci.yml`) razem
z testami hostowymi; job `CI` jest zbiorczym statusem wymaganym do merge.
