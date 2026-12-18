#!/usr/bin/env bash
#
# Build STM32H755 firmware (CM7 and/or CM4) with arm-none-eabi-gcc.
#
# Usage:
#   scripts/build_arm.sh [cm7|cm4|all] [output_dir]
#
# Environment overrides:
#   ARM_GCC      path / name of arm-none-eabi-gcc (default: arm-none-eabi-gcc)
#   ARM_OBJCOPY  path / name of arm-none-eabi-objcopy (default: derived)
#   ARM_SIZE     path / name of arm-none-eabi-size (default: derived)
#
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TARGET="${1:-all}"
OUT_ROOT="${2:-$ROOT/build/arm}"

ARM_GCC="${ARM_GCC:-arm-none-eabi-gcc}"
if [[ "$ARM_GCC" == */* ]]; then
  TOOL_DIR_PREFIX="$(dirname "$ARM_GCC")/"
else
  TOOL_DIR_PREFIX=""
fi
GCC_BASE="$(basename "$ARM_GCC")"
GCC_BASE="${GCC_BASE%.exe}"
TOOL_PREFIX="${GCC_BASE%gcc}"
ARM_OBJCOPY="${ARM_OBJCOPY:-${TOOL_DIR_PREFIX}${TOOL_PREFIX}objcopy}"
ARM_SIZE="${ARM_SIZE:-${TOOL_DIR_PREFIX}${TOOL_PREFIX}size}"

HAL_COMMON_SRCS=(
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_cortex.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma_ex.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_exti.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash_ex.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_gpio.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_hsem.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c_ex.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_mdma.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr_ex.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim_ex.c
  Common/Src/system_stm32h7xx_dualcore_boot_cm4_cm7.c
)

HAL_DRIVER_INCS=(
  Drivers/STM32H7xx_HAL_Driver/Inc
  Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
  Drivers/CMSIS/Device/ST/STM32H7xx/Include
  Drivers/CMSIS/Include
)

CM7_SRCS=(
  "${HAL_COMMON_SRCS[@]}"
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd_ex.c
  Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_usb.c
  Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c
  Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c
  Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c
  Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c
  CM7/Core/Src/main.c
  CM7/Core/Src/stm32h7xx_hal_msp.c
  CM7/Core/Src/stm32h7xx_it.c
  CM7/Core/Src/syscalls.c
  CM7/Core/Src/sysmem.c
  CM7/Core/Startup/startup_stm32h755zitx.s
  CM7/app/Src/app.c
  CM7/gcode/Src/gcode_parser.c
  CM7/ipc/Src/ipc_cm7.c
  CM7/logger/Src/logger.c
  CM7/machine_state/Src/machine_state.c
  CM7/motion_cmd/Src/gcode_arc.c
  CM7/motion_cmd/Src/motion_cmd_builder.c
  CM7/program_manager/Src/program_manager.c
  CM7/USB_DEVICE/App/usb_device.c
  CM7/USB_DEVICE/App/usbd_cdc_if.c
  CM7/USB_DEVICE/App/usbd_desc.c
  CM7/USB_DEVICE/App/usb_rx.c
  CM7/USB_DEVICE/App/usb_tx.c
  CM7/USB_DEVICE/Target/usbd_conf.c
)

CM7_INCS=(
  CM7/Core/Inc
  CM7/USB_DEVICE/App
  CM7/USB_DEVICE/Target
  Middlewares/ST/STM32_USB_Device_Library/Core/Inc
  Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
  .
  CM7/app/Inc
  CM7/gcode/Inc
  CM7/ipc/Inc
  CM7/logger/Inc
  CM7/machine_state/Inc
  CM7/motion_cmd/Inc
  CM7/program_manager/Inc
  CM4/ipc/Inc
  CM4/rt_status/Inc
  CM4/axis/Inc
  CM4/motion/Inc
)

CM4_SRCS=(
  "${HAL_COMMON_SRCS[@]}"
  CM4/Core/Src/main.c
  CM4/Core/Src/stm32h7xx_hal_msp.c
  CM4/Core/Src/stm32h7xx_it.c
  CM4/Core/Src/syscalls.c
  CM4/Core/Src/sysmem.c
  CM4/Core/Startup/startup_stm32h755zitx.s
  CM4/app/Src/app.c
  CM4/axis/Src/axis.c
  CM4/homing/Src/homing.c
  CM4/ipc/Src/ipc_cm4.c
  CM4/motion/Src/motion_exec.c
  CM4/motion/Src/motion_planner.c
  CM4/motion/Src/stepgen.c
  CM4/rt_status/Src/rt_status.c
  CM4/safety/Src/safety.c
  CM4/spindle/Src/spindle.c
)

CM4_INCS=(
  CM4/Core/Inc
  .
  CM4/app/Inc
  CM4/axis/Inc
  CM4/homing/Inc
  CM4/ipc/Inc
  CM4/motion/Inc
  CM4/rt_status/Inc
  CM4/safety/Inc
  CM4/spindle/Inc
)

build_core() {
  local core="$1"
  local cpu="$2"
  local fpu="$3"
  local out_dir="$OUT_ROOT/$core"
  local obj_dir="$out_dir/obj"
  local core_upper="${core^^}"
  local core_define="CORE_${core_upper}"
  local srcs_name="${core_upper}_SRCS"
  local incs_name="${core^^}_INCS"
  local -n srcs="$srcs_name"
  local -n incs="$incs_name"

  mkdir -p "$obj_dir"

  local cflags=(-mcpu="$cpu" -mthumb -mfpu="$fpu" -mfloat-abi=hard
                -Os -g3 -ffunction-sections -fdata-sections
                -Wall -std=gnu11
                -DUSE_HAL_DRIVER -DSTM32H755xx "-D$core_define"
                -DUSE_PWR_DIRECT_SMPS_SUPPLY)

  local inc_flags=()
  for inc in "${HAL_DRIVER_INCS[@]}" "${incs[@]}"; do
    inc_flags+=("-I$ROOT/$inc")
  done
  # "." entry means repository root
  for i in "${!inc_flags[@]}"; do
    case "${inc_flags[$i]}" in
      "-I$ROOT/.") inc_flags[$i]="-I$ROOT" ;;
    esac
  done

  local objs=()
  for src in "${srcs[@]}"; do
    local ext="${src##*.}"
    local obj="$obj_dir/$(echo "$src" | sed 's#[/.]#_#g').o"
    objs+=("$obj")

    if [[ "$ext" == "s" || "$ext" == "S" ]]; then
      "$ARM_GCC" "${cflags[@]}" "${inc_flags[@]}" -x assembler-with-cpp \
        -c "$ROOT/$src" -o "$obj"
    else
      "$ARM_GCC" "${cflags[@]}" "${inc_flags[@]}" -c "$ROOT/$src" -o "$obj"
    fi
  done

  "$ARM_GCC" -mcpu="$cpu" -mthumb -mfpu="$fpu" -mfloat-abi=hard \
    -T "$ROOT/$core_upper/STM32H755ZITX_FLASH.ld" \
    -Wl,-Map="$out_dir/firmware.map" -Wl,--gc-sections \
    -specs=nano.specs -specs=nosys.specs \
    -o "$out_dir/firmware.elf" "${objs[@]}" \
    -Wl,--start-group -lc -lm -Wl,--end-group

  "$ARM_OBJCOPY" -O ihex "$out_dir/firmware.elf" "$out_dir/firmware.hex"
  "$ARM_OBJCOPY" -O binary "$out_dir/firmware.elf" "$out_dir/firmware.bin"

  echo "== $core =="
  "$ARM_SIZE" "$out_dir/firmware.elf"
}

case "$TARGET" in
  cm7) build_core cm7 cortex-m7 fpv5-d16 ;;
  cm4) build_core cm4 cortex-m4 fpv4-sp-d16 ;;
  all)
    build_core cm7 cortex-m7 fpv5-d16
    build_core cm4 cortex-m4 fpv4-sp-d16
    ;;
  *)
    echo "usage: $0 [cm7|cm4|all] [output_dir]" >&2
    exit 2
    ;;
esac
