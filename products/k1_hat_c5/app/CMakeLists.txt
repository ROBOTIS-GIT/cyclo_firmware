cmake_minimum_required(VERSION 3.20)
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT REV MATCHES "^rev0[57]$")
  message(FATAL_ERROR "Choose REV=rev05 or REV=rev07")
endif()
set(BOARD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../boards/${REV}")
set(VENDOR "${CMAKE_CURRENT_SOURCE_DIR}/../../../third_party/stm32c5")
if(REV STREQUAL "rev05")
  project(k1_hat_c5 C)
else()
  project(k1_hat_c5_rev07 C)
endif()
add_executable(${CMAKE_PROJECT_NAME})
set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES SUFFIX ".elf")
set(CPU_FLAGS -mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb)
# Match the H5 apps' two optimized Newlib routines. All other functions
# still come from Nano. Extract in the revision-specific build directory.
execute_process(COMMAND ${CMAKE_C_COMPILER} ${CPU_FLAGS} -print-file-name=libc.a
  OUTPUT_VARIABLE MEMORY_LIBC OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
set(MEMORY_OBJECTS ${CMAKE_CURRENT_BINARY_DIR}/libc_a-memcpy.o ${CMAKE_CURRENT_BINARY_DIR}/libc_a-memset.o)
add_custom_command(OUTPUT ${MEMORY_OBJECTS}
  COMMAND ${CMAKE_AR} x "${MEMORY_LIBC}" libc_a-memcpy.o libc_a-memset.o
  DEPENDS "${MEMORY_LIBC}" VERBATIM)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${MEMORY_OBJECTS})

set(HAL ${VENDOR}/stm32c5xx_drivers)
set(LIBS ${CMAKE_CURRENT_SOURCE_DIR}/../../../libs)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${LIBS}/dxl_slave/sources.txt)
file(STRINGS ${LIBS}/dxl_slave/sources.txt DXL_CORE)
list(TRANSFORM DXL_CORE PREPEND "${LIBS}/dxl_slave/src/")
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
  application/main.c
  App/Src/app/app.c
  App/Src/bootloader/k1_hat_c5_app_boot_entry.c
  App/Src/dxl/k1_dxl_ct.c
  App/Src/dxl/k1_dxl_persist.c
  App/Src/dxl/k1_dxl_table.c
  App/Src/platform/board.c
  App/Src/platform/clock.c
  App/Src/platform/k1_stm32_eeprom_port.c
  App/Src/platform/k1_watchdog.c
  App/Src/platform/remote_uart5.c
  App/Src/platform/syscalls.c
  App/Src/platform/sysmem.c
  App/Src/services/bms_service.c
  App/Src/services/bms_modbus_protocol.c
  App/Src/services/bms_modbus_stream.c
  App/Src/services/c5_dxl_health.c
  App/Src/services/c5_dxl_boot_service.c
  App/Src/services/estop_service.c
  App/Src/services/led_service.c
  App/Src/services/k1_status_policy.c
  App/Src/services/k1_fault_log_service.c
  App/Src/services/remote_passthrough_service.c
  App/Src/services/remote_crsf_service.c
  App/Src/services/remote_crsf_input.c
  App/Src/services/remote_control_service.c
  App/Src/services/status_service.c
  ${VENDOR}/stm32c5xx_dfp/Source/Templates/system_stm32c5xx.c
  ../common/fet_startup.c
  ${VENDOR}/stm32c5xx_dfp/Source/startup_stm32c532xx.c
  ${DXL_CORE}
  ${LIBS}/dxl_slave/hal/dxl_crc_stm32.c
  ${LIBS}/dxl_stm32_uart_lpdma/src/dxl_stm32_uart_lpdma_tx_completion.c
  ${LIBS}/dxl_stm32_uart_lpdma/src/dxl_stm32_uart_lpdma.c
  ${LIBS}/cyclo_startup_wait/src/cyclo_startup_wait.c
  ${LIBS}/cyclo_foreground_watchdog/src/cyclo_foreground_watchdog.c
  ${LIBS}/cyclo_foreground_watchdog/src/cyclo_iwdg.c
  ${LIBS}/cyclo_firmware_framework/src/cyclo_boot_policy.c
  ${LIBS}/cyclo_firmware_framework/src/cyclo_ct_snapshot.c
  ${LIBS}/cyclo_firmware_framework/src/cyclo_dma_ring.c
  ${LIBS}/cyclo_firmware_framework/src/cyclo_dxl_device.c
  ${LIBS}/cyclo_firmware_framework/src/cyclo_persist_runtime.c
  ${LIBS}/cyclo_firmware_framework/src/cyclo_runtime.c
  ${LIBS}/cyclo_stm32_timebase/src/cyclo_stm32_timebase.c
  ${LIBS}/stm32c5_eeprom_port/src/stm32c5_eeprom_port.c
  ${LIBS}/stm32_eeprom/src/stm32_eeprom.c
  ${LIBS}/persistent_fault_log/src/persistent_fault_log.c
  ${LIBS}/persistent_fault_log/src/persistent_fault_log_recovery.c
  ${HAL}/hal/stm32c5xx_hal_flash.c
  ${HAL}/hal/stm32c5xx_hal_flash_itf.c
  ${BOARD_DIR}/mx_gpio_default.c
  generated/hal/mx_tim12.c
  generated/hal/mx_uart4.c
  generated/hal/mx_usart1.c
  generated/hal/mx_usart2.c
  ${HAL}/hal/stm32c5xx_hal.c
  ${HAL}/hal/stm32c5xx_hal_cortex.c
  ${HAL}/hal/stm32c5xx_hal_dma.c
  ${HAL}/hal/stm32c5xx_hal_gpio.c
  ${HAL}/hal/stm32c5xx_hal_q.c
  ${HAL}/hal/stm32c5xx_hal_rcc.c
  ${HAL}/hal/stm32c5xx_hal_tim.c
  ${HAL}/hal/stm32c5xx_hal_uart.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
  ${VENDOR}/arch/cmsis/CMSIS/Core/Include
  ${VENDOR}/stm32c5xx_dfp/Include
  ${HAL}/hal
  ${HAL}/ll
  ${HAL}/timebases
  ${BOARD_DIR}
  ${CMAKE_SOURCE_DIR}/App/Inc
  ${CMAKE_SOURCE_DIR}/generated/hal
  ${LIBS}/bootloader/include
  ${LIBS}/cyclo_firmware_framework/include
  ${LIBS}/cyclo_startup_wait/include
  ${LIBS}/cyclo_foreground_watchdog/include
  ${LIBS}/dxl_slave/include
  ${LIBS}/dxl_stm32_uart_lpdma/include
  ${LIBS}/cyclo_stm32_timebase/include
  ${LIBS}/stm32c5_eeprom_port/include
  ${LIBS}/stm32_eeprom/include
  ${LIBS}/persistent_fault_log/include
  ${HAL}/templates/common
)

target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
  ${CPU_FLAGS} -O2 -g3 -std=gnu11 -Wall -Wno-comment -fstack-usage
  -fdata-sections -ffunction-sections --specs=nano.specs --specs=nosys.specs
)

option(K1_HAT_DETAILED_PROFILING "Collect per-stage DXL timing and debugger counters" OFF)
if(K1_HAT_DETAILED_PROFILING)
  target_sources(${CMAKE_PROJECT_NAME} PRIVATE App/Src/services/c5_dxl_profile.c)
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
  STM32C532xx _RTE_
  DXL_ENABLE_PROFILE_MARKS=$<BOOL:${K1_HAT_DETAILED_PROFILING}>
  DXL_STM32_UART_LPDMA_PROFILE_MARKS=$<BOOL:${K1_HAT_DETAILED_PROFILING}>
  DXL_STM32_UART_LPDMA_DIAGNOSTICS=1
  DXL_STM32_UART_LPDMA_RX_WRAP_IRQ=1
  DXL_MAX_PACKET_SIZE=1152
  DXL_TX_BUFFER_SIZE=DXL_MAX_STUFFED_STATUS_SIZE
  DXL_CRC_STM32_HW=1
  DXL_CRC_STM32_STRICT_HW=1
  DXL_FAST_SW_CRC_MAX_BYTES=0
  DXL_CRC_STM32_CONFIG_HEADER="stm32c5xx_ll_crc.h"
)

# STM32C532CC has a fixed 256 KiB Flash. Keep the vendor Flash HAL from
# reading the security-sensitive runtime Flash-size information word while a
# journal erase/program operation is being prepared.
set_source_files_properties(
  ${HAL}/hal/stm32c5xx_hal_flash.c
  PROPERTIES
  COMPILE_FLAGS "-include ${CMAKE_SOURCE_DIR}/App/Inc/platform/k1_stm32c532_flash_geometry.h"
)

set_source_files_properties(
  application/main.c App/Src/services/k1_fault_log_service.c
  ${LIBS}/persistent_fault_log/src/persistent_fault_log.c
  ${LIBS}/persistent_fault_log/src/persistent_fault_log_recovery.c
  PROPERTIES COMPILE_OPTIONS "-mgeneral-regs-only"
)

set(SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/STM32C532XX_APP_FLASH.ld)
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS ${SCRIPT})
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
  -Wl,--wrap=SystemInit
  -Wl,-Map=${CMAKE_PROJECT_NAME}.map -Wl,--gc-sections
  -static
  --specs=nano.specs --specs=nosys.specs ${CPU_FLAGS} -T${SCRIPT}
)

# Resolve libc only after the application objects, including memcpy/memset.
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE -Wl,--start-group c m -Wl,--end-group)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O binary -S $<TARGET_FILE:${CMAKE_PROJECT_NAME}> $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.bin
  COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.hex
)
