cmake_minimum_required(VERSION 3.16)

project(sml_cnc_firmware_host_tests LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

enable_testing()

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")
set(HOST_DIR "${CMAKE_CURRENT_SOURCE_DIR}/host")
set(STUBS_DIR "${HOST_DIR}/stubs")

set(FW_INCLUDE_DIRS
    "${STUBS_DIR}"
    "${REPO_ROOT}"
    "${REPO_ROOT}/CM4/Core/Inc"
    "${REPO_ROOT}/CM7/app/Inc"
    "${REPO_ROOT}/CM7/gcode/Inc"
    "${REPO_ROOT}/CM7/ipc/Inc"
    "${REPO_ROOT}/CM7/logger/Inc"
    "${REPO_ROOT}/CM7/machine_state/Inc"
    "${REPO_ROOT}/CM7/motion_cmd/Inc"
    "${REPO_ROOT}/CM7/program_manager/Inc"
    "${REPO_ROOT}/CM7/USB_DEVICE/App"
    "${REPO_ROOT}/CM4/ipc/Inc"
    "${REPO_ROOT}/CM4/axis/Inc"
    "${REPO_ROOT}/CM4/motion/Inc"
    "${REPO_ROOT}/CM4/rt_status/Inc"
    "${REPO_ROOT}/CM4/safety/Inc"
    "${REPO_ROOT}/CM4/spindle/Inc"
    "${REPO_ROOT}/CM4/homing/Inc"
)

function(add_host_test NAME)
    add_executable(${NAME} ${ARGN})
    target_include_directories(${NAME} PRIVATE ${FW_INCLUDE_DIRS})
    target_compile_options(${NAME} PRIVATE -Wall -Wextra -Wno-unused-parameter)
    if(UNIX)
        target_link_libraries(${NAME} PRIVATE m)
    endif()
    add_test(NAME ${NAME} COMMAND ${NAME})
endfunction()

# --- CM7 logic -------------------------------------------------------------
add_host_test(test_machine_state
    host/test_machine_state.c
    ${REPO_ROOT}/CM7/machine_state/Src/machine_state.c)

add_host_test(test_gcode_parser
    host/test_gcode_parser.c
    ${REPO_ROOT}/CM7/gcode/Src/gcode_parser.c)

add_host_test(test_motion_cmd_builder
    host/test_motion_cmd_builder.c
    ${REPO_ROOT}/CM7/motion_cmd/Src/motion_cmd_builder.c
    ${REPO_ROOT}/CM7/motion_cmd/Src/gcode_arc.c
    ${REPO_ROOT}/CM7/machine_state/Src/machine_state.c
    ${REPO_ROOT}/CM7/gcode/Src/gcode_parser.c)

add_host_test(test_program_manager
    host/test_program_manager.c
    ${REPO_ROOT}/CM7/program_manager/Src/program_manager.c)

# --- CM4 logic -------------------------------------------------------------
add_host_test(test_axis
    host/test_axis.c
    ${REPO_ROOT}/CM4/axis/Src/axis.c)

add_host_test(test_spindle
    host/test_spindle.c
    host/mock_hal.c
    ${REPO_ROOT}/CM4/spindle/Src/spindle.c)

add_host_test(test_motion_planner
    host/test_motion_planner.c
    ${REPO_ROOT}/CM4/motion/Src/motion_planner.c)

add_host_test(test_stepgen
    host/test_stepgen.c
    host/mock_hal.c
    ${REPO_ROOT}/CM4/motion/Src/stepgen.c
    ${REPO_ROOT}/CM4/motion/Src/motion_planner.c
    ${REPO_ROOT}/CM4/axis/Src/axis.c
    ${REPO_ROOT}/CM4/safety/Src/safety.c)

add_host_test(test_rt_status
    host/test_rt_status.c
    host/mock_hal.c
    ${REPO_ROOT}/CM4/rt_status/Src/rt_status.c
    ${REPO_ROOT}/CM4/axis/Src/axis.c
    ${REPO_ROOT}/CM4/safety/Src/safety.c
    ${REPO_ROOT}/CM4/spindle/Src/spindle.c
    ${REPO_ROOT}/CM4/motion/Src/stepgen.c
    ${REPO_ROOT}/CM4/motion/Src/motion_planner.c
    ${REPO_ROOT}/CM4/motion/Src/motion_exec.c)

add_host_test(test_motion_exec
    host/test_motion_exec.c
    host/mock_hal.c
    ${REPO_ROOT}/CM4/motion/Src/motion_exec.c
    ${REPO_ROOT}/CM4/motion/Src/stepgen.c
    ${REPO_ROOT}/CM4/motion/Src/motion_planner.c
    ${REPO_ROOT}/CM4/axis/Src/axis.c
    ${REPO_ROOT}/CM4/safety/Src/safety.c)

# --- CM4 interrupt vector wiring -------------------------------------------
add_host_test(test_cm4_irq
    host/test_cm4_irq.c
    host/mock_hal.c
    ${REPO_ROOT}/CM4/Core/Src/stm32h7xx_it.c)

add_host_test(test_safety
    host/test_safety.c
    host/mock_hal.c
    ${REPO_ROOT}/CM4/safety/Src/safety.c
    ${REPO_ROOT}/CM4/axis/Src/axis.c)

add_host_test(test_homing
    host/test_homing.c
    host/mock_hal.c
    ${REPO_ROOT}/CM4/homing/Src/homing.c
    ${REPO_ROOT}/CM4/motion/Src/stepgen.c
    ${REPO_ROOT}/CM4/motion/Src/motion_planner.c
    ${REPO_ROOT}/CM4/axis/Src/axis.c
    ${REPO_ROOT}/CM4/safety/Src/safety.c)

# --- IPC mailbox + CM7 application flow (host mailbox storage) --------------
add_host_test(test_ipc
    host/test_ipc.c
    host/mock_hal.c
    ${REPO_ROOT}/CM7/ipc/Src/ipc_cm7.c
    ${REPO_ROOT}/CM4/ipc/Src/ipc_cm4.c
    ${REPO_ROOT}/CM7/logger/Src/logger.c)
target_compile_definitions(test_ipc PRIVATE IPC_MAILBOX_HOST_TEST)

add_host_test(test_app_cm7
    host/test_app_cm7.c
    host/mock_hal.c
    ${REPO_ROOT}/CM7/app/Src/app.c
    ${REPO_ROOT}/CM7/motion_cmd/Src/motion_cmd_builder.c
    ${REPO_ROOT}/CM7/motion_cmd/Src/gcode_arc.c
    ${REPO_ROOT}/CM7/gcode/Src/gcode_parser.c
    ${REPO_ROOT}/CM7/machine_state/Src/machine_state.c
    ${REPO_ROOT}/CM7/program_manager/Src/program_manager.c
    ${REPO_ROOT}/CM7/ipc/Src/ipc_cm7.c
    ${REPO_ROOT}/CM4/ipc/Src/ipc_cm4.c
    ${REPO_ROOT}/CM7/logger/Src/logger.c)
target_compile_definitions(test_app_cm7 PRIVATE IPC_MAILBOX_HOST_TEST)

add_host_test(test_usb_rx
    host/test_usb_rx.c
    ${REPO_ROOT}/CM7/USB_DEVICE/App/usb_rx.c)

add_host_test(test_usb_tx
    host/test_usb_tx.c
    ${REPO_ROOT}/CM7/USB_DEVICE/App/usb_tx.c)

add_host_test(test_version
    host/test_version.c)
