cmake_minimum_required(VERSION 3.17)

if(NOT PICO_SDK_PATH AND DEFINED ENV{PICO_SDK_PATH})
  set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}")
endif()
if(NOT PICO_SDK_PATH)
  get_filename_component(PICO_SDK_PATH "${CMAKE_CURRENT_LIST_DIR}/.cache/pico-sdk" ABSOLUTE)
endif()
set(PICO_BOARD pico CACHE STRING "Raspberry Pi Pico RP2040")
set(PICO_NO_PICOTOOL 1 CACHE BOOL "UF2 is generated and verified by scripts/uf2.py")
include("${PICO_SDK_PATH}/external/pico_sdk_import.cmake")

project(jpbb_pico_rev6 C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(TINYUSB_OPT_OS OPT_OS_NONE)
pico_sdk_init()

if(NOT PICO_RP2040 OR NOT PICO_BOARD STREQUAL "pico")
  message(FATAL_ERROR "This firmware is for the original RP2040 Raspberry Pi Pico on JPBB Rev6")
endif()
if(NOT PICO_SDK_VERSION_STRING VERSION_EQUAL "2.3.1")
  message(FATAL_ERROR "Use the pinned Pico SDK 2.3.1; run scripts/bootstrap.sh")
endif()

set(JPBB_AUTHORITY_CHANNEL 5 CACHE STRING "S.BUS authority channel (3..16, one-based)")
set(JPBB_SERVO_NEUTRAL_US 1500 CACHE STRING "Manual steering center in microseconds")
if(NOT JPBB_AUTHORITY_CHANNEL MATCHES "^([3-9]|1[0-6])$")
  message(FATAL_ERROR "JPBB_AUTHORITY_CHANNEL must be an integer from 3 to 16")
endif()
if(NOT JPBB_SERVO_NEUTRAL_US MATCHES "^1[0-9][0-9][0-9]$" OR JPBB_SERVO_NEUTRAL_US LESS_EQUAL 1000)
  message(FATAL_ERROR "JPBB_SERVO_NEUTRAL_US must be an integer from 1001 to 1999")
endif()
math(EXPR rev6_mode_index "${JPBB_AUTHORITY_CHANNEL} - 1")

add_executable(jpbb_pico_rev6
  src/main.c
  src/rev6_hal.c
  src/rev6_core.c
  src/rev6_config.c
  src/rev6_led.c
  src/rev6_sbus.c
  src/rev6_transport.c
  src/usb_descriptors.c
  src/jpbb_protocol.c
)
target_include_directories(jpbb_pico_rev6 PRIVATE
  "${CMAKE_CURRENT_LIST_DIR}/include"
)
target_compile_options(jpbb_pico_rev6 PRIVATE -Wall -Wextra)
# Reserve the last two sectors only in the linker. Changing the SDK's physical
# PICO_FLASH_SIZE_BYTES would also prohibit flash_range_program on these pages.
math(EXPR rev6_settings_offset "2 * 1024 * 1024 - 2 * 4096")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/rev6/pico_flash_region.ld"
     "FLASH(rx) : ORIGIN = 0x10000000, LENGTH = ${rev6_settings_offset}\n")
pico_add_linker_script_override_path(jpbb_pico_rev6
  "${CMAKE_CURRENT_BINARY_DIR}/rev6" FILES pico_flash_region.ld)
foreach(axis STEERING THROTTLE)
  set(JPBB_${axis}_RAW "172,992,1811" CACHE STRING "Receiver min,neutral,max in S.BUS units")
  if(NOT "${JPBB_${axis}_RAW}" MATCHES "^(0|[1-9][0-9]*),(0|[1-9][0-9]*),(0|[1-9][0-9]*)$")
    message(FATAL_ERROR "Invalid ${axis} calibration")
  endif()
  if(NOT (CMAKE_MATCH_1 LESS CMAKE_MATCH_2 AND CMAKE_MATCH_2 LESS CMAKE_MATCH_3 AND CMAKE_MATCH_3 LESS 2048))
    message(FATAL_ERROR "Invalid ${axis} range")
  endif()
  target_compile_definitions(jpbb_pico_rev6 PRIVATE
    REV6_${axis}_RAW_MIN=${CMAKE_MATCH_1}U
    REV6_${axis}_RAW_MID=${CMAKE_MATCH_2}U
    REV6_${axis}_RAW_MAX=${CMAKE_MATCH_3}U)
endforeach()
target_compile_definitions(jpbb_pico_rev6 PRIVATE
  REV6_SBUS_MODE_CHANNEL=${rev6_mode_index}
  REV6_MANUAL_SERVO_NEUTRAL_US=${JPBB_SERVO_NEUTRAL_US}
  REV6_SETTINGS_OFFSET=${rev6_settings_offset}
  PICO_STACK_SIZE=0x1000
  PICO_STDIO_USB=0
  PICO_STDIO_UART=0
  PICO_STDIO_USB_ENABLE_RESET_VIA_BAUD_RATE=0
  PICO_STDIO_USB_ENABLE_RESET_VIA_VENDOR_INTERFACE=0
)
target_link_libraries(jpbb_pico_rev6 PRIVATE
  pico_stdlib pico_unique_id pico_bootrom pico_flash hardware_flash
  hardware_adc hardware_clocks hardware_gpio hardware_irq hardware_pwm
  hardware_sync hardware_uart hardware_watchdog
  tinyusb_device tinyusb_board
)
pico_enable_stdio_usb(jpbb_pico_rev6 0)
pico_enable_stdio_uart(jpbb_pico_rev6 0)
pico_set_program_name(jpbb_pico_rev6 "JPBB Rev6 Pico")
pico_set_program_version(jpbb_pico_rev6 "0.3.0-cal")
pico_add_extra_outputs(jpbb_pico_rev6)
