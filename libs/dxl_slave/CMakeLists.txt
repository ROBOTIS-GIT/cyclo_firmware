cmake_minimum_required(VERSION 3.10)
project(dxl_slave C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Compiler flags
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -Wpedantic")
set(CMAKE_C_FLAGS_DEBUG "-g -O0 -DDEBUG")
set(CMAKE_C_FLAGS_RELEASE "-O2 -DNDEBUG")

# Options
option(BUILD_TESTS "Build test suite" ON)
option(BUILD_EXAMPLES "Build examples" ON)
option(BUILD_SHARED "Build shared library" OFF)

# Include directories
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/hal
)

# Source files
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/sources.txt")
file(STRINGS sources.txt DXL_CORE)
set(DXL_SLAVE_SOURCES src/dxl_crc_sw.c)
foreach(source IN LISTS DXL_CORE)
    list(APPEND DXL_SLAVE_SOURCES src/${source})
endforeach()

set(DXL_HAL_LINUX_SOURCES
    hal/dxl_hal_linux.c
)

# Static library
add_library(dxl_slave_static STATIC ${DXL_SLAVE_SOURCES})
target_include_directories(dxl_slave_static PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# Linux HAL library (for testing on Linux)
add_library(dxl_hal_linux STATIC ${DXL_HAL_LINUX_SOURCES})
target_include_directories(dxl_hal_linux PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/hal
)
target_link_libraries(dxl_hal_linux dxl_slave_static)

# Shared library (optional)
if(BUILD_SHARED)
    add_library(dxl_slave SHARED ${DXL_SLAVE_SOURCES})
    target_include_directories(dxl_slave PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
endif()

# Tests
if(BUILD_TESTS)
    enable_testing()

    # Test utilities
    set(TEST_SOURCES
        test/unity.c
        test/test_utils.c
    )

    # CRC test
    add_executable(test_crc test/test_crc.c ${TEST_SOURCES})
    target_include_directories(test_crc PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/test
    )
    target_link_libraries(test_crc dxl_slave_static)
    add_test(NAME test_crc COMMAND test_crc)

    # Stuffing test
    add_executable(test_stuffing test/test_stuffing.c ${TEST_SOURCES})
    target_include_directories(test_stuffing PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/test
    )
    target_link_libraries(test_stuffing dxl_slave_static)
    add_test(NAME test_stuffing COMMAND test_stuffing)

    # Parser test
    add_executable(test_parser test/test_parser.c ${TEST_SOURCES})
    target_include_directories(test_parser PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/test
    )
    target_link_libraries(test_parser dxl_slave_static dxl_hal_linux)
    add_test(NAME test_parser COMMAND test_parser)

    # Instructions test
    add_executable(test_instructions test/test_instructions.c ${TEST_SOURCES})
    target_include_directories(test_instructions PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/test
    )
    target_link_libraries(test_instructions dxl_slave_static dxl_hal_linux)
    add_test(NAME test_instructions COMMAND test_instructions)

    # Integration test
    add_executable(test_integration test/test_integration.c ${TEST_SOURCES})
    target_include_directories(test_integration PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/test
    )
    target_link_libraries(test_integration dxl_slave_static dxl_hal_linux)
    add_test(NAME test_integration COMMAND test_integration)

    # Fast DMA/ring engine test
    add_executable(test_fast_engine test/test_fast_engine.c ${TEST_SOURCES})
    target_include_directories(test_fast_engine PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/test
    )
    target_link_libraries(test_fast_engine dxl_slave_static)
    add_test(NAME test_fast_engine COMMAND test_fast_engine)

    add_executable(test_indirect_transactions test/test_indirect_transactions.c)
    target_link_libraries(test_indirect_transactions dxl_slave_static)
    add_test(NAME test_indirect_transactions COMMAND test_indirect_transactions)

    # Keep CMake coverage aligned with Make, including production feature flags.
    add_executable(test_large_scale test/test_large_scale.c ${TEST_SOURCES})
    target_include_directories(test_large_scale PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
    target_link_libraries(test_large_scale dxl_slave_static dxl_hal_linux)
    add_test(NAME test_large_scale COMMAND test_large_scale)

    foreach(variant nonstrict strict strict_failure)
        add_executable(test_crc_stm32_${variant}
            test/test_crc_stm32_${variant}.c hal/dxl_crc_stm32.c test/unity.c)
        target_include_directories(test_crc_stm32_${variant} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
        target_compile_definitions(test_crc_stm32_${variant} PRIVATE DXL_CRC_STM32_HW=1)
        if(variant STREQUAL "nonstrict")
            target_sources(test_crc_stm32_${variant} PRIVATE src/dxl_crc_sw.c)
            target_compile_definitions(test_crc_stm32_${variant} PRIVATE DXL_CRC_STM32_STRICT_HW=0)
        else()
            target_compile_definitions(test_crc_stm32_${variant} PRIVATE DXL_CRC_STM32_STRICT_HW=1)
        endif()
        add_test(NAME test_crc_stm32_${variant} COMMAND test_crc_stm32_${variant})
    endforeach()

    foreach(variant opt_dispatch opt_dispatch_production fast_sync_opt fast_sync_opt_disabled timed_slot_disabled production_fast_engine)
        if(variant STREQUAL "production_fast_engine")
            set(variant_test test/test_fast_engine.c)
        elseif(variant STREQUAL "opt_dispatch_production")
            set(variant_test test/test_opt_dispatch.c)
        else()
            set(variant_test test/test_${variant}.c)
        endif()
        add_executable(test_${variant} ${variant_test} ${TEST_SOURCES}
            ${DXL_SLAVE_SOURCES} ${DXL_HAL_LINUX_SOURCES})
        target_include_directories(test_${variant} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
        if(variant STREQUAL "opt_dispatch_production")
            target_compile_definitions(test_${variant} PRIVATE DXL_ENABLE_FAST_SYNC_OPT=1 DXL_ENABLE_PROFILE_MARKS=0)
        elseif(variant STREQUAL "fast_sync_opt" OR variant STREQUAL "opt_dispatch")
            target_compile_definitions(test_${variant} PRIVATE DXL_ENABLE_FAST_SYNC_OPT=1)
        elseif(NOT variant STREQUAL "timed_slot_disabled")
            target_compile_definitions(test_${variant} PRIVATE DXL_ENABLE_FAST_SYNC_OPT=0)
        endif()
        if(variant STREQUAL "production_fast_engine")
            target_compile_definitions(test_${variant} PRIVATE DXL_TX_BUFFER_SIZE=DXL_MAX_STUFFED_STATUS_SIZE)
        endif()
        if(NOT variant STREQUAL "fast_sync_opt_disabled")
            target_compile_definitions(test_${variant} PRIVATE DXL_ENABLE_TIMED_SLOT=0)
        endif()
        add_test(NAME test_${variant} COMMAND test_${variant})
    endforeach()

    # Add custom target to run all tests
    add_custom_target(check
        COMMAND ${CMAKE_CTEST_COMMAND} --output-on-failure
        DEPENDS test_indirect_transactions test_crc test_stuffing test_parser test_instructions test_integration test_fast_engine
            test_large_scale test_crc_stm32_nonstrict test_crc_stm32_strict test_crc_stm32_strict_failure
            test_opt_dispatch test_opt_dispatch_production test_fast_sync_opt test_fast_sync_opt_disabled test_timed_slot_disabled test_production_fast_engine
    )
endif()

# Examples
if(BUILD_EXAMPLES)
    add_executable(simple_servo examples/simple_servo.c)
    target_link_libraries(simple_servo dxl_slave_static dxl_hal_linux)
    if(BUILD_TESTS)
        find_package(Python3 COMPONENTS Interpreter QUIET)
        if(Python3_Interpreter_FOUND)
            add_dependencies(check simple_servo)
            add_test(NAME test_simple_servo COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/test/test_simple_servo.py $<TARGET_FILE:simple_servo>)
        endif()
    endif()
endif()

# Installation
install(TARGETS dxl_slave_static
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
)

install(DIRECTORY include/
    DESTINATION include
    FILES_MATCHING PATTERN "*.h"
)

# Print configuration summary
message(STATUS "")
message(STATUS "=== DXL Slave Library Configuration ===")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "Build tests: ${BUILD_TESTS}")
message(STATUS "Build examples: ${BUILD_EXAMPLES}")
message(STATUS "Build shared library: ${BUILD_SHARED}")
message(STATUS "========================================")
message(STATUS "")
