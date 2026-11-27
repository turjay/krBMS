cmake_minimum_required(VERSION 3.24)

project(krBMS
    VERSION 1.0.0
    DESCRIPTION "krBMS - Formula Student Master Battery Management System"
    LANGUAGES C ASM
)

# Project-wide C11 baseline
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# Export compile commands for IntelliSense / tooling
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Explicit build target selector: HOST or STM32G473
set(KRBMS_BUILD_TARGET "HOST" CACHE STRING "Build target architecture (HOST or STM32G473)")
set_property(CACHE KRBMS_BUILD_TARGET PROPERTY STRINGS HOST STM32G473)

option(KRBMS_ENABLE_COVERAGE "Enable gcov coverage instrumentation for HOST builds" OFF)
option(KRBMS_ENABLE_SANITIZERS "Enable ASan/UBSan on HOST builds (requires compiler runtime support)" OFF)
set(KRBMS_SANITIZER_MODE "OFF" CACHE STRING "Host sanitizer mode (OFF, ASAN_UBSAN, TSAN)")
set_property(CACHE KRBMS_SANITIZER_MODE PROPERTY STRINGS OFF ASAN_UBSAN TSAN)
option(KRBMS_BUILD_SIL "Build host Software-in-the-Loop (SIL) simulation executables" ON)

set(KRBMS_STM32CUBEG4_DIR "${CMAKE_SOURCE_DIR}/external/STM32CubeG4" CACHE PATH
    "Path to STM32CubeG4 v1.6.3 (obtain from https://github.com/STMicroelectronics/STM32CubeG4)"
)

include(cmake/compiler_warnings.cmake)

# ==============================================================================
# Core Hardware-Independent Firmware Library (shared cleanly across ARM & HOST)
# ==============================================================================
add_library(kr_core STATIC
    firmware/services/kr_timebase.c
    firmware/services/kr_hr_time.c
    firmware/services/kr_cfg.c
    firmware/services/kr_data_mgr.c
    firmware/services/kr_diag_log.c
    firmware/safety/kr_sdc_if.c
    firmware/safety/kr_sys_mon.c
    firmware/safety/kr_soa.c
    firmware/safety/kr_fault_mgr.c
    firmware/safety/kr_fault_event.c
    firmware/safety/kr_bms_sm.c
    firmware/safety/kr_safety_sup.c
    firmware/config/kr_cfg_defaults.c
    firmware/drivers/adi/kr_adi_proto.c
    firmware/drivers/adi/kr_adbms6822.c
    firmware/drivers/adi/kr_isospi.c
    firmware/drivers/adi/kr_adbms6830b.c
    firmware/drivers/adi/kr_adbms2950.c
    firmware/drivers/adi/kr_adi_chain.c
    firmware/acquisition/kr_calib.c
    firmware/acquisition/kr_sensor_conv.c
    firmware/acquisition/kr_meas_val.c
    firmware/acquisition/kr_afe_acq.c
    firmware/estimation/kr_curr_integ.c
    firmware/estimation/kr_ocv_model.c
    firmware/estimation/kr_soh.c
    firmware/estimation/kr_state_est.c
    firmware/control/kr_op_limits.c
    firmware/control/kr_balancing.c
    firmware/can/kr_can_codec.c
    firmware/can/kr_can_queue.c
    firmware/can/kr_can_comm.c
    firmware/application/kr_app_runtime.c
)

target_include_directories(kr_core PUBLIC
    ${CMAKE_SOURCE_DIR}/firmware/include
    ${CMAKE_SOURCE_DIR}/firmware/config
    ${CMAKE_SOURCE_DIR}/config
)

target_link_libraries(kr_core PRIVATE kr_strict_warnings PUBLIC m)

# Ensure IEEE-754 compliance (NaN / Inf checks remain valid)
if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    target_compile_options(kr_core PRIVATE
        $<$<COMPILE_LANGUAGE:C>:-fno-finite-math-only>
    )
endif()

# ==============================================================================
# Target ARM Build: STM32G473RET6 (Cortex-M4F, Hard-Float ABI, Native FreeRTOS)
# ==============================================================================
if(KRBMS_BUILD_TARGET STREQUAL "STM32G473")
    if(NOT CMAKE_CROSSCOMPILING)
        message(FATAL_ERROR
            "KRBMS_BUILD_TARGET=STM32G473 requires the ARM cross-compilation toolchain file "
            "(cmake/toolchains/arm-none-eabi-gcc.cmake)."
        )
    endif()

    if(DEFINED ENV{KRBMS_STM32CUBEG4_DIR} AND NOT "$ENV{KRBMS_STM32CUBEG4_DIR}" STREQUAL "")
        set(_KR_CUBEG4_ROOT "$ENV{KRBMS_STM32CUBEG4_DIR}")
    else()
        set(_KR_CUBEG4_ROOT "${KRBMS_STM32CUBEG4_DIR}")
    endif()
    file(TO_CMAKE_PATH "${_KR_CUBEG4_ROOT}" _KR_CUBEG4_ROOT)

    set(_KR_HAL_INC "${_KR_CUBEG4_ROOT}/Drivers/STM32G4xx_HAL_Driver/Inc")
    set(_KR_HAL_SRC "${_KR_CUBEG4_ROOT}/Drivers/STM32G4xx_HAL_Driver/Src")
    set(_KR_CMSIS_CORE_INC "${_KR_CUBEG4_ROOT}/Drivers/CMSIS/Include")
    set(_KR_CMSIS_DEV_INC "${_KR_CUBEG4_ROOT}/Drivers/CMSIS/Device/ST/STM32G4xx/Include")

    foreach(_req_path
        "${_KR_HAL_INC}/stm32g4xx_hal.h"
        "${_KR_HAL_SRC}/stm32g4xx_hal.c"
        "${_KR_CMSIS_CORE_INC}/core_cm4.h"
        "${_KR_CMSIS_DEV_INC}/stm32g473xx.h"
    )
        if(NOT EXISTS "${_req_path}")
            message(FATAL_ERROR
                "Required STM32CubeG4 file missing: ${_req_path}\n"
                "Set KRBMS_STM32CUBEG4_DIR to a valid STM32CubeG4 v1.6.3 tree."
            )
        endif()
    endforeach()

    # Consistent Cortex-M4F Hard-Float ABI across ALL target objects & linker
    add_library(kr_stm32_abi INTERFACE)
    target_compile_options(kr_stm32_abi INTERFACE
        $<$<COMPILE_LANGUAGE:C,ASM>:
            -mcpu=cortex-m4
            -mthumb
            -mfpu=fpv4-sp-d16
            -mfloat-abi=hard
            -ffunction-sections
            -fdata-sections
        >
        $<$<COMPILE_LANGUAGE:C>:-fstack-usage>
    )
    target_compile_definitions(kr_stm32_abi INTERFACE
        USE_HAL_DRIVER
        STM32G473xx
        KRBMS_TARGET_STM32G4=1
    )

    # Apply target ABI cleanly to kr_core as well
    target_link_libraries(kr_core PRIVATE kr_stm32_abi)

    # Minimal verified STM32CubeG4 HAL + CMSIS subset (SYSTEM includes suppress vendor noise)
    add_library(kr_stm32cubeg4_hal STATIC
        "${_KR_HAL_SRC}/stm32g4xx_hal.c"
        "${_KR_HAL_SRC}/stm32g4xx_hal_cortex.c"
        "${_KR_HAL_SRC}/stm32g4xx_hal_gpio.c"
        "${_KR_HAL_SRC}/stm32g4xx_hal_rcc.c"
        "${_KR_HAL_SRC}/stm32g4xx_hal_rcc_ex.c"
        "${_KR_HAL_SRC}/stm32g4xx_hal_pwr.c"
        "${_KR_HAL_SRC}/stm32g4xx_hal_pwr_ex.c"
        "${_KR_HAL_SRC}/stm32g4xx_hal_flash.c"
        "${_KR_HAL_SRC}/stm32g4xx_hal_flash_ex.c"
    )
    target_include_directories(kr_stm32cubeg4_hal SYSTEM PUBLIC
        "${_KR_HAL_INC}"
        "${_KR_CMSIS_CORE_INC}"
        "${_KR_CMSIS_DEV_INC}"
    )
    target_include_directories(kr_stm32cubeg4_hal PUBLIC
        "${CMAKE_SOURCE_DIR}/firmware/platform/stm32g4"
    )
    target_compile_options(kr_stm32cubeg4_hal PRIVATE
        $<$<COMPILE_LANGUAGE:C>:-std=c11 -w>
    )
    target_link_libraries(kr_stm32cubeg4_hal PUBLIC kr_stm32_abi)

    # Native FreeRTOS-Kernel V11.3.0 LTS (Static Allocation Only; NO heap_x.c)
    add_library(kr_freertos STATIC
        third_party/freertos/tasks.c
        third_party/freertos/queue.c
        third_party/freertos/list.c
        third_party/freertos/portable/GCC/ARM_CM4F/port.c
    )
    target_include_directories(kr_freertos SYSTEM PUBLIC
        ${CMAKE_SOURCE_DIR}/third_party/freertos/include
        ${CMAKE_SOURCE_DIR}/third_party/freertos/portable/GCC/ARM_CM4F
    )
    target_include_directories(kr_freertos PUBLIC
        ${CMAKE_SOURCE_DIR}/firmware/platform/freertos
        ${CMAKE_SOURCE_DIR}/firmware/include
        ${CMAKE_SOURCE_DIR}/firmware/platform/stm32g4
    )
    target_compile_options(kr_freertos PRIVATE
        $<$<COMPILE_LANGUAGE:C>:-std=c11 -Wall -Wextra -Wno-unused-parameter>
    )
    target_link_libraries(kr_freertos PUBLIC kr_stm32_abi kr_stm32cubeg4_hal)

    # Target Platform Implementation (Platform adapters)
    add_library(kr_platform_stm32 STATIC
        firmware/platform/stm32g4/kr_platform_stm32.c
        firmware/platform/stm32g4/kr_platform_spi_can_stm32.c
        firmware/platform/stm32g4/kr_hr_time_stm32.c
    )
    target_include_directories(kr_platform_stm32 PUBLIC
        ${CMAKE_SOURCE_DIR}/firmware/platform/stm32g4
        ${CMAKE_SOURCE_DIR}/firmware/platform/freertos
        ${CMAKE_SOURCE_DIR}/firmware/include
    )
    target_link_libraries(kr_platform_stm32 PUBLIC
        kr_stm32_abi
        kr_stm32cubeg4_hal
        kr_freertos
        kr_strict_warnings
    )
    # Isolate CMSIS SystemCoreClock file from strict pedantic cast warnings only in system_stm32g4xx.c
    set_source_files_properties(firmware/platform/stm32g4/system_stm32g4xx.c PROPERTIES
        COMPILE_OPTIONS "-Wno-sign-conversion;-Wno-conversion"
    )

    # Target Firmware Executable (physical outputs fail-closed until target HW verified)
    # Startup ASM, SystemInit, vector ISR overrides, and FreeRTOS hooks are linked directly
    # as object files (not archives) so strong ISR/hook symbols override weak defaults.
    set(_KR_LINKER_SCRIPT "${CMAKE_SOURCE_DIR}/firmware/platform/stm32g4/STM32G473RETX_FLASH.ld")
    add_executable(krBMS.elf
        firmware/platform/stm32g4/startup_stm32g473xx.s
        firmware/platform/stm32g4/system_stm32g4xx.c
        firmware/platform/stm32g4/stm32g4xx_it.c
        firmware/platform/freertos/kr_freertos_hooks.c
        firmware/application/main.c
        firmware/application/kr_app_tasks.c
    )
    target_include_directories(krBMS.elf PRIVATE
        ${CMAKE_SOURCE_DIR}/firmware/application
        ${CMAKE_SOURCE_DIR}/firmware/include
        ${CMAKE_SOURCE_DIR}/firmware/platform/freertos
        ${CMAKE_SOURCE_DIR}/firmware/platform/stm32g4
    )
    target_link_libraries(krBMS.elf PRIVATE
        -Wl,--start-group
        kr_core
        kr_platform_stm32
        kr_freertos
        kr_stm32cubeg4_hal
        -Wl,--end-group
        kr_stm32_abi
        kr_strict_warnings
    )
    target_link_options(krBMS.elf PRIVATE
        -mcpu=cortex-m4
        -mthumb
        -mfpu=fpv4-sp-d16
        -mfloat-abi=hard
        -Wl,--gc-sections
        -Wl,--print-memory-usage
        -Wl,-Map=${CMAKE_BINARY_DIR}/krBMS.map
        --specs=nano.specs
        --specs=nosys.specs
        -T${_KR_LINKER_SCRIPT}
    )
    set_target_properties(krBMS.elf PROPERTIES
        LINK_DEPENDS "${_KR_LINKER_SCRIPT}"
    )

    # Post-build artifacts: .hex, .bin, and size report
    add_custom_command(TARGET krBMS.elf POST_BUILD
        COMMAND ${ARM_OBJCOPY_EXECUTABLE} -O ihex $<TARGET_FILE:krBMS.elf> ${CMAKE_BINARY_DIR}/krBMS.hex
        COMMAND ${ARM_OBJCOPY_EXECUTABLE} -O binary -S $<TARGET_FILE:krBMS.elf> ${CMAKE_BINARY_DIR}/krBMS.bin
        COMMAND ${ARM_SIZE_EXECUTABLE} --format=berkeley $<TARGET_FILE:krBMS.elf>
        COMMENT "Generating krBMS.hex, krBMS.bin and reporting ELF section sizes"
    )

# ==============================================================================
# Native Host Build: Unit Tests (Unity + CTest), Coverage, SIL & Static Analysis
# ==============================================================================
elseif(KRBMS_BUILD_TARGET STREQUAL "HOST")
    if(CMAKE_CROSSCOMPILING)
        message(FATAL_ERROR "HOST build target cannot run with cross-compilation enabled.")
    endif()

    target_compile_definitions(kr_core PUBLIC KRBMS_TARGET_HOST=1)

    if(KRBMS_ENABLE_COVERAGE)
        target_compile_options(kr_core PRIVATE --coverage -O0 -g3)
        target_link_options(kr_core INTERFACE --coverage)
    endif()

    if(KRBMS_ENABLE_SANITIZERS AND KRBMS_SANITIZER_MODE STREQUAL "OFF")
        set(KRBMS_SANITIZER_MODE "ASAN_UBSAN")
    endif()

    if(NOT KRBMS_SANITIZER_MODE STREQUAL "OFF")
        if(MINGW)
            message(FATAL_ERROR
                "Host sanitizers (${KRBMS_SANITIZER_MODE}) are unavailable in Windows MinGW64 GCC. "
                "Use Linux GCC/Clang with preset LinuxASanUBSan or LinuxTSan."
            )
        endif()
        if(KRBMS_SANITIZER_MODE STREQUAL "ASAN_UBSAN")
            target_compile_options(kr_core PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
            target_link_options(kr_core INTERFACE -fsanitize=address,undefined)
        elseif(KRBMS_SANITIZER_MODE STREQUAL "TSAN")
            target_compile_options(kr_core PRIVATE -fsanitize=thread -fno-omit-frame-pointer)
            target_link_options(kr_core INTERFACE -fsanitize=thread)
        else()
            message(FATAL_ERROR "Unsupported KRBMS_SANITIZER_MODE='${KRBMS_SANITIZER_MODE}'.")
        endif()
    endif()

    # Unity test harness (third-party MIT)
    add_library(unity STATIC
        third_party/unity/src/unity.c
    )
    target_include_directories(unity SYSTEM PUBLIC
        ${CMAKE_SOURCE_DIR}/third_party/unity/src
    )
    target_compile_options(unity PRIVATE -std=c11 -Wall -Wextra)

    # Host deterministic platform mock & pthread synchronization adapter
    find_package(Threads REQUIRED)
    add_library(kr_platform_host STATIC
        tests/mocks/kr_platform_host.c
    )
    target_include_directories(kr_platform_host PUBLIC
        ${CMAKE_SOURCE_DIR}/tests/mocks
        ${CMAKE_SOURCE_DIR}/firmware/include
    )
    target_link_libraries(kr_platform_host PUBLIC
        kr_core
        Threads::Threads
        kr_strict_warnings
    )
    target_compile_definitions(kr_platform_host PUBLIC KRBMS_TARGET_HOST=1)

    if(KRBMS_ENABLE_COVERAGE)
        target_compile_options(kr_platform_host PRIVATE --coverage -O0 -g3)
        target_link_options(kr_platform_host INTERFACE --coverage)
    endif()

    # Host-only deterministic virtual ADI & synthetic battery plant (STRICTLY EXCLUDED from ARM builds)
    add_library(kr_adi_emulator STATIC
        tests/emulator/kr_adi_emulator.c
        tests/emulator/kr_batt_plant.c
    )
    target_include_directories(kr_adi_emulator PUBLIC
        ${CMAKE_SOURCE_DIR}/tests/emulator
    )
    target_link_libraries(kr_adi_emulator PUBLIC
        kr_core
        kr_platform_host
        kr_strict_warnings
    )

    # CTest Integration
    enable_testing()

    function(kr_add_host_test TEST_NAME TEST_SRC)
        add_executable(${TEST_NAME} ${TEST_SRC})
        target_link_libraries(${TEST_NAME} PRIVATE
            kr_core
            kr_platform_host
            unity
            kr_strict_warnings
        )
        if(KRBMS_ENABLE_COVERAGE)
            target_compile_options(${TEST_NAME} PRIVATE --coverage -O0 -g3)
            target_link_options(${TEST_NAME} PRIVATE --coverage)
        endif()
        add_test(NAME ${TEST_NAME} COMMAND ${TEST_NAME})
    endfunction()

    kr_add_host_test(test_cfg tests/unit/test_cfg.c)
    kr_add_host_test(test_timebase tests/unit/test_timebase.c)
    kr_add_host_test(test_hr_time tests/unit/test_hr_time.c)
    kr_add_host_test(test_data_mgr tests/unit/test_data_mgr.c)
    kr_add_host_test(test_adi_proto tests/unit/test_adi_proto.c)
    kr_add_host_test(test_adbms6830b tests/unit/test_adbms6830b.c)
    kr_add_host_test(test_adbms2950 tests/unit/test_adbms2950.c)
    kr_add_host_test(test_calib_and_sensors tests/unit/test_calib_and_sensors.c)
    kr_add_host_test(test_meas_val tests/unit/test_meas_val.c)
    kr_add_host_test(test_platform_safety tests/platform/test_platform_safety.c)
    kr_add_host_test(test_soa_and_safety_cfg tests/unit/test_soa_and_safety_cfg.c)
    kr_add_host_test(test_fault_mgr_and_events tests/unit/test_fault_mgr_and_events.c)
    kr_add_host_test(test_bms_sm tests/unit/test_bms_sm.c)

    kr_add_host_test(test_isospi tests/unit/test_isospi.c)
    target_link_libraries(test_isospi PRIVATE kr_adi_emulator)

    kr_add_host_test(test_adi_chain_faults tests/integration/test_adi_chain_faults.c)
    target_link_libraries(test_adi_chain_faults PRIVATE kr_adi_emulator)

    kr_add_host_test(test_afe_acq_pipeline tests/integration/test_afe_acq_pipeline.c)
    target_link_libraries(test_afe_acq_pipeline PRIVATE kr_adi_emulator)

    kr_add_host_test(test_safety_supervisor tests/integration/test_safety_supervisor.c)
    target_link_libraries(test_safety_supervisor PRIVATE kr_adi_emulator)

    kr_add_host_test(test_ocv_and_curr_integ tests/unit/test_ocv_and_curr_integ.c)

    kr_add_host_test(test_ekf_and_soh tests/unit/test_ekf_and_soh.c)
    target_include_directories(test_ekf_and_soh PRIVATE ${CMAKE_SOURCE_DIR}/tests/fixtures)

    kr_add_host_test(test_est_integration tests/integration/test_est_integration.c)
    target_link_libraries(test_est_integration PRIVATE kr_adi_emulator)

    kr_add_host_test(test_op_limits tests/unit/test_op_limits.c)
    kr_add_host_test(test_balancing tests/unit/test_balancing.c)
    target_link_libraries(test_balancing PRIVATE kr_adi_emulator)
    kr_add_host_test(test_ctrl_integration tests/integration/test_ctrl_integration.c)
    target_link_libraries(test_ctrl_integration PRIVATE kr_adi_emulator)
    kr_add_host_test(test_can_codec tests/unit/test_can_codec.c)
    kr_add_host_test(test_can_queue_and_comm tests/unit/test_can_queue_and_comm.c)
    kr_add_host_test(test_can_integration tests/integration/test_can_integration.c)
    target_link_libraries(test_can_integration PRIVATE kr_adi_emulator)
    kr_add_host_test(test_sys_mon_and_diag_log tests/unit/test_sys_mon_and_diag_log.c)
    target_link_libraries(test_sys_mon_and_diag_log PRIVATE kr_adi_emulator)
    kr_add_host_test(test_rtos_concurrency tests/integration/test_rtos_concurrency.c)
    target_link_libraries(test_rtos_concurrency PRIVATE Threads::Threads kr_adi_emulator)
    kr_add_host_test(test_safety_invariants tests/integration/test_safety_invariants.c)
    target_link_libraries(test_safety_invariants PRIVATE kr_adi_emulator)
    kr_add_host_test(test_configuration_boundaries tests/unit/test_configuration_boundaries.c)
    target_link_libraries(test_configuration_boundaries PRIVATE kr_adi_emulator)
    kr_add_host_test(test_fault_injection_and_timing tests/integration/test_fault_injection_and_timing.c)
    target_link_libraries(test_fault_injection_and_timing PRIVATE kr_adi_emulator)
    kr_add_host_test(test_fuzz_properties tests/unit/test_fuzz_properties.c)

    if(KRBMS_BUILD_SIL)
        add_executable(kr_platform_sil
            simulation/platform_sil.c
        )
        target_link_libraries(kr_platform_sil PRIVATE
            kr_core
            kr_platform_host
            kr_strict_warnings
        )
        add_test(NAME platform_sil_smoke COMMAND kr_platform_sil)

        add_executable(kr_adi_driver_sil
            simulation/adi_driver_sil.c
        )
        target_link_libraries(kr_adi_driver_sil PRIVATE
            kr_core
            kr_platform_host
            kr_adi_emulator
            kr_strict_warnings
        )
        add_test(NAME adi_sil_smoke COMMAND kr_adi_driver_sil)

        add_executable(kr_acquisition_sil
            simulation/acquisition_sil.c
        )
        target_link_libraries(kr_acquisition_sil PRIVATE
            kr_core
            kr_platform_host
            kr_adi_emulator
            kr_strict_warnings
        )
        add_test(NAME acquisition_sil_scenarios COMMAND kr_acquisition_sil)

        add_executable(kr_safety_sil
            simulation/safety_sil.c
        )
        target_link_libraries(kr_safety_sil PRIVATE
            kr_core
            kr_platform_host
            kr_adi_emulator
            kr_strict_warnings
        )
        add_test(NAME safety_sil_scenarios COMMAND kr_safety_sil)

        add_executable(kr_estimation_sil
            simulation/estimation_sil.c
        )
        target_link_libraries(kr_estimation_sil PRIVATE
            kr_core
            kr_platform_host
            kr_adi_emulator
            kr_strict_warnings
        )
        add_test(NAME estimation_sil_scenarios COMMAND kr_estimation_sil)

        add_executable(kr_control_sil
            simulation/control_sil.c
        )
        target_link_libraries(kr_control_sil PRIVATE
            kr_core
            kr_platform_host
            kr_adi_emulator
            kr_strict_warnings
        )
        add_test(NAME control_sil_scenarios COMMAND kr_control_sil)

        add_executable(kr_can_sil
            simulation/can_sil.c
        )
        target_link_libraries(kr_can_sil PRIVATE
            kr_core
            kr_platform_host
            kr_strict_warnings
        )
        add_test(NAME can_sil_scenarios COMMAND kr_can_sil)

        add_executable(kr_system_integration_sil
            simulation/system_integration_sil.c
        )
        target_link_libraries(kr_system_integration_sil PRIVATE
            kr_core
            kr_platform_host
            kr_adi_emulator
            kr_strict_warnings
        )
        add_test(NAME system_sil_scenarios COMMAND kr_system_integration_sil)

        add_executable(kr_system_stress_sil
            simulation/system_stress_sil.c
        )
        target_link_libraries(kr_system_stress_sil PRIVATE
            kr_core
            kr_platform_host
            kr_adi_emulator
            kr_strict_warnings
        )
        add_test(NAME system_stress_sil COMMAND kr_system_stress_sil)

        add_executable(kr_endurance_sil
            simulation/endurance_sil.c
        )
        target_compile_options(kr_endurance_sil PRIVATE -O2)
        target_link_libraries(kr_endurance_sil PRIVATE
            kr_core
            kr_platform_host
            kr_adi_emulator
            kr_strict_warnings
        )
        # CTest runs deterministic 180,000 ms (18,000 cycles) subset; standalone accepts full 24h (8,640,000 ticks)
        add_test(NAME endurance_sil COMMAND kr_endurance_sil 18000)

        add_executable(kr_can_sil_bridge
            simulation/kr_can_sil_bridge.c
        )
        target_link_libraries(kr_can_sil_bridge PRIVATE
            kr_core
            kr_platform_host
            kr_adi_emulator
            kr_strict_warnings
        )
    endif()

    # Optional gcov coverage summary target
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(KRBMS_ENABLE_COVERAGE AND Python3_FOUND)
        add_custom_target(coverage_report
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/verification/run_coverage.py ${CMAKE_BINARY_DIR}
            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
            COMMENT "Collecting gcov coverage summary for krBMS core & safety modules"
        )
    endif()

    # Cppcheck static analysis custom target
    find_program(CPPCHECK_EXECUTABLE NAMES cppcheck cppcheck.exe)
    if(CPPCHECK_EXECUTABLE)
        get_filename_component(_CPPCHECK_BIN_DIR "${CPPCHECK_EXECUTABLE}" DIRECTORY)
        get_filename_component(_CPPCHECK_ROOT_DIR "${_CPPCHECK_BIN_DIR}" DIRECTORY)
        set(_CPPCHECK_WORK_DIR "${CMAKE_SOURCE_DIR}")
        if(EXISTS "${_CPPCHECK_ROOT_DIR}/share/Cppcheck/cfg/std.cfg")
            # Strawberry Perl portable Cppcheck looks for std.cfg in CWD when compiled FILESDIR is absent
            set(_CPPCHECK_WORK_DIR "${_CPPCHECK_ROOT_DIR}/share/Cppcheck/cfg")
        endif()
        add_custom_target(static_analysis
            COMMAND ${CPPCHECK_EXECUTABLE}
                --enable=warning,style,performance,portability
                --std=c11
                --check-level=exhaustive
                --inline-suppr
                --error-exitcode=1
                --suppress=missingIncludeSystem
                --suppress=unusedFunction
                -DKRBMS_TARGET_HOST=1
                -I ${CMAKE_SOURCE_DIR}/firmware/include
                -I ${CMAKE_SOURCE_DIR}/firmware/config
                -I ${CMAKE_SOURCE_DIR}/config
                -I ${CMAKE_SOURCE_DIR}/tests/mocks
                ${CMAKE_SOURCE_DIR}/firmware/services
                ${CMAKE_SOURCE_DIR}/firmware/safety
                ${CMAKE_SOURCE_DIR}/firmware/drivers/adi
                ${CMAKE_SOURCE_DIR}/firmware/acquisition
                ${CMAKE_SOURCE_DIR}/firmware/estimation
                ${CMAKE_SOURCE_DIR}/firmware/control
                ${CMAKE_SOURCE_DIR}/firmware/can
                ${CMAKE_SOURCE_DIR}/firmware/config
                ${CMAKE_SOURCE_DIR}/firmware/application
                ${CMAKE_SOURCE_DIR}/firmware/platform/freertos
                ${CMAKE_SOURCE_DIR}/firmware/platform/stm32g4/kr_platform_stm32.c
                ${CMAKE_SOURCE_DIR}/firmware/platform/stm32g4/kr_platform_spi_can_stm32.c
                ${CMAKE_SOURCE_DIR}/firmware/platform/stm32g4/kr_hr_time_stm32.c
            WORKING_DIRECTORY ${_CPPCHECK_WORK_DIR}
            COMMENT "Running Cppcheck static analysis on krBMS-maintained firmware sources"
        )
    endif()

else()
    message(FATAL_ERROR "Unsupported KRBMS_BUILD_TARGET='${KRBMS_BUILD_TARGET}'. Expected HOST or STM32G473.")
endif()
