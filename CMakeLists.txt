cmake_minimum_required(VERSION 3.20)

project(fil VERSION 0.1.0 LANGUAGES CXX)

if(NOT DEFINED CMAKE_EXPORT_COMPILE_COMMANDS
    OR "${CMAKE_EXPORT_COMPILE_COMMANDS}" STREQUAL "")
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON CACHE BOOL
        "Generate compile_commands.json for clangd" FORCE)
endif()

# CMake generates this database in the build tree. Point clangd at the
# source-root database so it follows whichever out-of-tree build was configured
# most recently, regardless of that build directory's name.
if(CMAKE_EXPORT_COMPILE_COMMANDS
    AND CMAKE_GENERATOR MATCHES "Ninja|Makefiles"
    AND NOT CMAKE_BINARY_DIR STREQUAL CMAKE_SOURCE_DIR)
    set(FIL_COMPILE_COMMANDS_LINK "${CMAKE_SOURCE_DIR}/compile_commands.json")
    file(REMOVE "${FIL_COMPILE_COMMANDS_LINK}")
    file(CREATE_LINK
        "${CMAKE_BINARY_DIR}/compile_commands.json"
        "${FIL_COMPILE_COMMANDS_LINK}"
        SYMBOLIC
    )
endif()

# The emulator's normal mode is a performance-sensitive interpreter. Keep
# explicit Debug/sanitizer builds available, but do not silently produce an
# unoptimized executable when a single-config generator is used without a
# build type.
if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS Debug Release RelWithDebInfo MinSizeRel)
endif()

option(FIL_BUILD_TESTS "Build fil tests" ON)
option(FIL_ENABLE_PER_INSTRUCTION_AUDIT "Register the slow PER instruction audit test" OFF)
option(FIL_BUILD_DOCS "Add the Doxygen HTML documentation target" ON)
option(FIL_ENABLE_ASAN "Enable AddressSanitizer" OFF)
option(FIL_ENABLE_UBSAN "Enable UndefinedBehaviorSanitizer" OFF)
option(FIL_ENABLE_IPO "Enable supported interprocedural optimization in non-sanitized builds" ON)
option(FIL_ENABLE_NATIVE "Optimize for the build host CPU (non-portable binaries)" OFF)
option(FIL_ENABLE_PCH "Precompile common standard-library headers for faster compiles" ON)
option(FIL_ENABLE_MICRO_JIT "Build the bespoke FilIR stencil JIT backend" ON)
option(FIL_MICRO_JIT_DUMP "Enable debug output of emitted micro-JIT words" OFF)
option(FIL_PGO_GENERATE "Instrument a Clang build to generate a PGO profile" OFF)
set(FIL_PGO_PROFILE "" CACHE FILEPATH "Clang PGO profile (.profdata) to use when optimizing fil")
set(FIL_PER_FIRMWARE_DIR "" CACHE PATH "Optional PER firmware output directory for compatibility tests")

if(FIL_PGO_GENERATE AND FIL_PGO_PROFILE)
    message(FATAL_ERROR "FIL_PGO_GENERATE and FIL_PGO_PROFILE are mutually exclusive")
endif()
if((FIL_PGO_GENERATE OR FIL_PGO_PROFILE) AND (FIL_ENABLE_ASAN OR FIL_ENABLE_UBSAN))
    message(FATAL_ERROR "PGO cannot be combined with the configured sanitizers")
endif()
if((FIL_PGO_GENERATE OR FIL_PGO_PROFILE)
    AND NOT CMAKE_CXX_COMPILER_ID MATCHES "^(AppleClang|Clang)$")
    message(FATAL_ERROR "FIL PGO currently requires Clang or AppleClang")
endif()
if(FIL_PGO_PROFILE AND NOT EXISTS "${FIL_PGO_PROFILE}")
    message(FATAL_ERROR "FIL_PGO_PROFILE does not exist: ${FIL_PGO_PROFILE}")
endif()

# --- Build speed -------------------------------------------------------------
# A precompiled header removes repeated standard-library parsing from every
# translation unit. It deliberately contains only standard headers, so editing
# a project header does not invalidate it. Restricted to Clang, the toolchain
# used for development, where PCH + IPO + ccache are verified together. PGO
# builds skip the PCH because the profile flow is sensitive to exact per-TU
# instrumentation.
set(FIL_PCH_HEADERS
    <algorithm>
    <array>
    <atomic>
    <bit>
    <bitset>
    <chrono>
    <cstddef>
    <cstdint>
    <cstring>
    <deque>
    <filesystem>
    <fstream>
    <functional>
    <iomanip>
    <limits>
    <map>
    <memory>
    <mutex>
    <optional>
    <span>
    <sstream>
    <stdexcept>
    <string>
    <string_view>
    <thread>
    <unordered_map>
    <utility>
    <variant>
    <vector>
)

set(FIL_USE_PCH OFF)
if(FIL_ENABLE_PCH
    AND CMAKE_CXX_COMPILER_ID MATCHES "^(AppleClang|Clang)$"
    AND NOT FIL_PGO_GENERATE
    AND NOT FIL_PGO_PROFILE)
    set(FIL_USE_PCH ON)
endif()

# Clang records include mtimes in a precompiled header, so the PCH bytes (and
# with them every ccache entry for PCH-using translation units) would differ on
# each fresh configure. Reproducible PCHs keep ccache hits across build trees.
set(FIL_PCH_COMPILE_OPTIONS "")
if(FIL_USE_PCH)
    set(FIL_PCH_COMPILE_OPTIONS -Xclang -fno-pch-timestamp)
endif()

# Reuse ccache/sccache when it is installed. A compiler path that already
# resolves to a cache wrapper (for example a ~/.local/bin/c++ symlink) must not
# be wrapped a second time, so only the environment is prefixed in that case.
set(FIL_COMPILER_CACHE OFF)
if(NOT MSVC)
    find_program(FIL_CCACHE_PROGRAM NAMES ccache sccache)
    if(FIL_CCACHE_PROGRAM)
        file(REAL_PATH "${CMAKE_CXX_COMPILER}" FIL_CXX_COMPILER_REAL)
        get_filename_component(FIL_CXX_COMPILER_REAL_NAME "${FIL_CXX_COMPILER_REAL}" NAME)
        if(FIL_CXX_COMPILER_REAL_NAME MATCHES "^(ccache|sccache)")
            set(FIL_COMPILER_CACHE ON)
        endif()
    endif()
endif()

# ccache only caches translation units that use a precompiled header when the
# pch_defines and time_macros sloppiness settings are active. The PCH here is
# standard-library only (no __DATE__/__TIME__/project macros), so the sloppy
# settings are safe, and `cmake -E env` supplies them without requiring every
# developer to export them. An explicit CCACHE_SLOPPINESS from the environment
# is preserved and extended.
set(FIL_CCACHE_SLOPPINESS "pch_defines,time_macros")
if(DEFINED ENV{CCACHE_SLOPPINESS} AND NOT "$ENV{CCACHE_SLOPPINESS}" STREQUAL "")
    if("$ENV{CCACHE_SLOPPINESS}" MATCHES "pch_defines")
        set(FIL_CCACHE_SLOPPINESS "$ENV{CCACHE_SLOPPINESS}")
    else()
        set(FIL_CCACHE_SLOPPINESS "$ENV{CCACHE_SLOPPINESS},pch_defines,time_macros")
    endif()
endif()

if(NOT CMAKE_CXX_COMPILER_LAUNCHER)
    if(FIL_COMPILER_CACHE)
        if(FIL_USE_PCH)
            set(CMAKE_CXX_COMPILER_LAUNCHER
                "${CMAKE_COMMAND};-E;env;CCACHE_SLOPPINESS=${FIL_CCACHE_SLOPPINESS}"
                CACHE STRING "Compiler launcher" FORCE)
        endif()
    elseif(FIL_CCACHE_PROGRAM)
        set(FIL_COMPILER_CACHE ON)
        if(FIL_USE_PCH)
            set(CMAKE_CXX_COMPILER_LAUNCHER
                "${CMAKE_COMMAND};-E;env;CCACHE_SLOPPINESS=${FIL_CCACHE_SLOPPINESS};${FIL_CCACHE_PROGRAM}"
                CACHE STRING "Compiler launcher" FORCE)
        else()
            set(CMAKE_CXX_COMPILER_LAUNCHER "${FIL_CCACHE_PROGRAM}"
                CACHE STRING "Compiler launcher" FORCE)
        endif()
        message(STATUS "Compiler cache: ${FIL_CCACHE_PROGRAM}")
    endif()
elseif(FIL_USE_PCH AND CMAKE_CXX_COMPILER_LAUNCHER MATCHES "ccache|sccache"
    AND NOT CMAKE_CXX_COMPILER_LAUNCHER MATCHES "SLOPPINESS")
    message(STATUS
        "Precompiled headers need CCACHE_SLOPPINESS=${FIL_CCACHE_SLOPPINESS} "
        "to remain cacheable; the configured compiler launcher does not set it")
endif()

set(FIL_IPO_SUPPORTED OFF)
if(FIL_ENABLE_IPO AND NOT FIL_ENABLE_ASAN AND NOT FIL_ENABLE_UBSAN)
    include(CheckIPOSupported)
    check_ipo_supported(RESULT FIL_IPO_SUPPORTED OUTPUT FIL_IPO_ERROR LANGUAGES CXX)
    if(NOT FIL_IPO_SUPPORTED)
        message(WARNING "Interprocedural optimization is unavailable: ${FIL_IPO_ERROR}")
    endif()
endif()

set(FIL_NATIVE_CPU_FLAG "")
if(FIL_ENABLE_NATIVE)
    if(CMAKE_CROSSCOMPILING)
        message(STATUS "Host CPU tuning disabled for cross-compilation")
    elseif(CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|AppleClang|Clang)$")
        include(CheckCXXCompilerFlag)
        check_cxx_compiler_flag("-march=native" FIL_HAS_MARCH_NATIVE)
        if(FIL_HAS_MARCH_NATIVE)
            set(FIL_NATIVE_CPU_FLAG "-march=native")
        else()
            check_cxx_compiler_flag("-mcpu=native" FIL_HAS_MCPU_NATIVE)
            if(FIL_HAS_MCPU_NATIVE)
                set(FIL_NATIVE_CPU_FLAG "-mcpu=native")
            endif()
        endif()
    endif()
    if(FIL_NATIVE_CPU_FLAG)
        message(STATUS "Host CPU tuning: ${FIL_NATIVE_CPU_FLAG}")
    elseif(NOT CMAKE_CROSSCOMPILING)
        message(WARNING "Host CPU tuning unavailable; using portable compiler defaults")
    endif()
endif()

# GCC enables -Wimplicit-fallthrough (through -Wextra), -Wnull-dereference, and
# -Wmaybe-uninitialized (through -Wall); Clang leaves those off, so name them
# explicitly to report the same diagnostic classes. GCC's -Wconversion also
# depends on optimization, so compare Clang and GCC output in a Release build.
set(FIL_WARNING_FLAGS
    -Wall
    -Wextra
    -Wpedantic
    -Wconversion
    -Wsign-conversion
)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    list(APPEND FIL_WARNING_FLAGS
        -Wimplicit-fallthrough
        -Wconditional-uninitialized
        -Wnull-dereference
    )
endif()

function(fil_set_project_options target)
    target_compile_features(${target} PUBLIC cxx_std_20)
    set_target_properties(${target} PROPERTIES
        CXX_EXTENSIONS OFF
    )
    if(FIL_IPO_SUPPORTED)
        set_property(TARGET ${target} PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
        set_property(TARGET ${target} PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELWITHDEBINFO TRUE)
        set_property(TARGET ${target} PROPERTY INTERPROCEDURAL_OPTIMIZATION_MINSIZEREL TRUE)
    endif()

    if(FIL_NATIVE_CPU_FLAG)
        target_compile_options(${target} PRIVATE "${FIL_NATIVE_CPU_FLAG}")
    endif()

    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /permissive-)
    else()
        target_compile_options(${target} PRIVATE ${FIL_WARNING_FLAGS})
    endif()

    if(FIL_ENABLE_ASAN OR FIL_ENABLE_UBSAN)
        if(MSVC)
            message(FATAL_ERROR "FIL_ENABLE_ASAN and FIL_ENABLE_UBSAN are not configured for MSVC")
        endif()

        set(sanitizers "")
        if(FIL_ENABLE_ASAN)
            list(APPEND sanitizers "address")
        endif()
        if(FIL_ENABLE_UBSAN)
            list(APPEND sanitizers "undefined")
        endif()
        list(JOIN sanitizers "," sanitizer_list)

        target_compile_options(${target} PRIVATE
            -fno-omit-frame-pointer
            "-fsanitize=${sanitizer_list}"
        )
        target_link_options(${target} PRIVATE
            "-fsanitize=${sanitizer_list}"
        )
    endif()
endfunction()

add_library(fil_core STATIC
    src/cli/arguments.cpp
    src/cli/cli.cpp
    src/cli/compare_stlink.cpp
    src/cli/debug.cpp
    src/cli/inspect.cpp
    src/cli/live_network.cpp
    src/cli/network_protocol.cpp
    src/cli/network_setup.cpp
    src/cli/run_board.cpp
    src/cli/run_network.cpp
    src/cli/run_report.cpp
    src/cli/serve_protocol.cpp
    src/common/error.cpp
    src/common/format.cpp
    src/config/config.cpp
    src/cpu/cortex_m4.cpp
    src/cpu/effect_summary.cpp
    src/cpu/forward_execution.cpp
    src/cpu/decoder.cpp
    src/cpu/execute.cpp
    src/cpu/jit.cpp
    src/cpu/micro_jit.cpp
    src/cpu/native_execution.cpp
    src/cpu/native_stack.cpp
    src/cpu/micro_jit_ir.cpp
    src/cpu/native_ir.cpp
    src/cpu/native_trace.cpp
    src/cpu/native_region.cpp
    src/cortexm/exceptions.cpp
    src/cortexm/system_control.cpp
    src/debug/gdb_server.cpp
    src/debug/live_gdb.cpp
    src/debug/memory_map.cpp
    src/debug/monitor.cpp
    src/debug/registers.cpp
    src/debug/rsp.cpp
    src/debug/tcp_listener.cpp
    src/devices/can_bus.cpp
    src/elf/elf_loader.cpp
    src/hardware/comparison.cpp
    src/mem/address.cpp
    src/mem/mcu_map.cpp
    src/mem/memory_bus.cpp
    src/mem/mmio_router.cpp
    src/sim/event_loop.cpp
    src/sim/lane_horizon.cpp
    src/sim/board.cpp
    src/sim/trace.cpp
    src/sim/stimulus.cpp
    src/sim/world.cpp
    src/stm32g4/adc.cpp
    src/stm32g4/crc.cpp
    src/stm32g4/dma.cpp
    src/stm32g4/exti.cpp
    src/stm32g4/flash.cpp
    src/stm32g4/fdcan.cpp
    src/stm32g4/gpio.cpp
    src/stm32g4/peripheral.cpp
    src/stm32g4/pwr.cpp
    src/stm32g4/rcc.cpp
    src/stm32g4/spi.cpp
    src/stm32g4/stm32g4.cpp
    src/stm32g4/tim.cpp
    src/stm32g4/usart.cpp
    src/stm32g4/watchdog.cpp
)
find_package(Threads REQUIRED)
target_link_libraries(fil_core PUBLIC Threads::Threads)
target_include_directories(fil_core PUBLIC include)
fil_set_project_options(fil_core)

target_compile_definitions(fil_core PUBLIC FIL_ENABLE_MICRO_JIT=$<BOOL:${FIL_ENABLE_MICRO_JIT}>)

if(FIL_USE_PCH)
    target_compile_options(fil_core PRIVATE ${FIL_PCH_COMPILE_OPTIONS})
    target_precompile_headers(fil_core PRIVATE ${FIL_PCH_HEADERS})
endif()
if(FIL_MICRO_JIT_DUMP)
    target_compile_definitions(fil_core PRIVATE FIL_MICRO_JIT_DUMP=1)
endif()

add_executable(fil src/main.cpp)
target_link_libraries(fil PRIVATE fil_core)
fil_set_project_options(fil)

if(FIL_PGO_GENERATE)
    target_compile_options(fil_core PRIVATE -fprofile-instr-generate)
    target_compile_options(fil PRIVATE -fprofile-instr-generate)
    target_link_options(fil PRIVATE -fprofile-instr-generate)
elseif(FIL_PGO_PROFILE)
    target_compile_options(fil_core PRIVATE "-fprofile-instr-use=${FIL_PGO_PROFILE}")
    target_compile_options(fil PRIVATE "-fprofile-instr-use=${FIL_PGO_PROFILE}")
    target_link_options(fil PRIVATE "-fprofile-instr-use=${FIL_PGO_PROFILE}")
    # The compiler flag names the profile but does not make it a build input.
    # Retraining at the same path must invalidate every profiled object too.
    get_filename_component(fil_profile_dependency "${FIL_PGO_PROFILE}" ABSOLUTE
        BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
    foreach(fil_profile_target IN ITEMS fil_core fil)
        get_target_property(fil_profile_sources ${fil_profile_target} SOURCES)
        set_property(SOURCE ${fil_profile_sources} APPEND PROPERTY
            OBJECT_DEPENDS "${fil_profile_dependency}")
    endforeach()
endif()

find_program(FIL_ARM_NONE_EABI_GCC arm-none-eabi-gcc)
if(FIL_ARM_NONE_EABI_GCC)
    add_custom_target(firmware_tests
        COMMAND ${CMAKE_COMMAND} -E env
            ARM_NONE_EABI_GCC=${FIL_ARM_NONE_EABI_GCC}
            ${PROJECT_SOURCE_DIR}/tools/build_test_firmware.sh
        WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
        COMMENT "Regenerating committed Cortex-M firmware fixtures"
        VERBATIM
    )
endif()

if(FIL_BUILD_DOCS)
    find_package(Doxygen QUIET)
    if(Doxygen_FOUND)
        add_custom_target(docs
            COMMAND ${DOXYGEN_EXECUTABLE} ${PROJECT_SOURCE_DIR}/Doxyfile
            WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
            COMMENT "Generating light-themed HTML documentation"
            VERBATIM
        )
    else()
        message(STATUS "Doxygen not found; the 'docs' target is unavailable")
    endif()
endif()

if(FIL_BUILD_TESTS)
    include(CTest)
    enable_testing()
    add_subdirectory(tests)
    if(FIL_PER_FIRMWARE_DIR)
        set(FIL_PER_GENERATED_CONFIG_DIR "${CMAKE_CURRENT_BINARY_DIR}/per-smoke-configs")
        file(MAKE_DIRECTORY "${FIL_PER_GENERATED_CONFIG_DIR}")
        set(FIL_PER_MCU_CONFIG "${PROJECT_SOURCE_DIR}/configs/mcus/stm32g474retx.json")
        set(FIL_PER_NETWORK_BOARDS "")
        set(FIL_PER_NETWORK_COMPLETE TRUE)
        set(FIL_PER_AUDIT_ELFS "")

        foreach(per_board IN ITEMS
            g4_testing dashboard main_module torque_vector a_box front_driveline rear_driveline
        )
            set(per_elf "${FIL_PER_FIRMWARE_DIR}/${per_board}/${per_board}.elf")
            if(EXISTS "${per_elf}")
                list(APPEND FIL_PER_AUDIT_ELFS "${per_elf}")
                add_test(NAME "fil.per.inspect_${per_board}" COMMAND fil inspect-elf "${per_elf}")

                file(READ "${PROJECT_SOURCE_DIR}/configs/boards/${per_board}.json" per_config_json)
                string(REGEX REPLACE
                    "\"mcu\"[ \t]*:[ \t]*\"[^\"]*\""
                    "\"mcu\": \"${FIL_PER_MCU_CONFIG}\""
                    per_config_json "${per_config_json}"
                )
                string(REGEX REPLACE
                    "\"elf\"[ \t]*:[ \t]*\"[^\"]*\""
                    "\"elf\": \"${per_elf}\""
                    per_config_json "${per_config_json}"
                )
                set(per_generated_config "${FIL_PER_GENERATED_CONFIG_DIR}/${per_board}.json")
                file(WRITE "${per_generated_config}" "${per_config_json}")

                add_test(
                    NAME "fil.per.run_${per_board}_10ms"
                    COMMAND fil run "${per_generated_config}"
                        --duration 10ms
                        --instruction-budget 1000000
                        --strict-mmio
                        --no-detect-spin
                )
                set_tests_properties("fil.per.run_${per_board}_10ms" PROPERTIES
                    PASS_REGULAR_EXPRESSION "unknown_mmio: +0"
                    TIMEOUT 30
                    LABELS "per;integration"
                )

                if(per_board STREQUAL "g4_testing")
                    add_test(
                        NAME fil.per.run_g4_testing_1s
                        COMMAND ${CMAKE_COMMAND}
                            "-DFIL_EXECUTABLE=$<TARGET_FILE:fil>"
                            "-DFIL_EMULATOR=$<TARGET_PROPERTY:fil,CROSSCOMPILING_EMULATOR>"
                            "-DBOARD_CONFIG=${per_generated_config}"
                            -P "${PROJECT_SOURCE_DIR}/tests/cmake/run_per_g4_smoke.cmake"
                    )
                    set_tests_properties(fil.per.run_g4_testing_1s PROPERTIES
                        TIMEOUT 120
                        LABELS "per;integration;long"
                    )
                endif()

                if(NOT per_board STREQUAL "g4_testing")
                    list(APPEND FIL_PER_NETWORK_BOARDS "${per_generated_config}")
                endif()
            elseif(NOT per_board STREQUAL "g4_testing")
                set(FIL_PER_NETWORK_COMPLETE FALSE)
            endif()
        endforeach()

        list(LENGTH FIL_PER_AUDIT_ELFS FIL_PER_AUDIT_ELF_COUNT)
        if(FIL_ENABLE_PER_INSTRUCTION_AUDIT AND FIL_PER_AUDIT_ELF_COUNT EQUAL 7)
            find_program(FIL_BASH_EXECUTABLE NAMES bash)
            find_program(FIL_JQ_EXECUTABLE NAMES jq)
            find_program(FIL_ARM_NONE_EABI_OBJDUMP NAMES arm-none-eabi-objdump)
            if(FIL_BASH_EXECUTABLE AND FIL_JQ_EXECUTABLE AND FIL_ARM_NONE_EABI_OBJDUMP)
                add_test(
                    NAME fil.per.audit_instructions
                    COMMAND "${FIL_BASH_EXECUTABLE}"
                        "${PROJECT_SOURCE_DIR}/tools/audit_per_instructions.sh"
                        --fil "$<TARGET_FILE:fil>"
                        --objdump "${FIL_ARM_NONE_EABI_OBJDUMP}"
                        --report "${CMAKE_CURRENT_BINARY_DIR}/per-instruction-audit.json"
                        ${FIL_PER_AUDIT_ELFS}
                )
                set_tests_properties(fil.per.audit_instructions PROPERTIES
                    TIMEOUT 900
                    LABELS "per;integration;static"
                )
            else()
                message(STATUS
                    "Bash, jq, or arm-none-eabi-objdump unavailable; "
                    "the opt-in PER instruction audit test will not be added"
                )
            endif()
        endif()

        if(FIL_PER_NETWORK_COMPLETE)
            file(READ "${PROJECT_SOURCE_DIR}/configs/networks/per_vehicle.json" per_network_template_json)
            string(JSON per_network_buses_json GET "${per_network_template_json}" buses)
            set(per_network_json "{\n  \"schema_version\": 1,\n  \"name\": \"per_vehicle_smoke\",\n")
            string(APPEND per_network_json
                "  \"buses\": ${per_network_buses_json},\n"
            )
            string(APPEND per_network_json "  \"boards\": [")
            set(per_network_board_index 0)
            foreach(per_board_config IN LISTS FIL_PER_NETWORK_BOARDS)
                if(per_network_board_index GREATER 0)
                    string(APPEND per_network_json ", ")
                endif()
                string(APPEND per_network_json "\"${per_board_config}\"")
                math(EXPR per_network_board_index "${per_network_board_index} + 1")
            endforeach()
            string(APPEND per_network_json "]\n}\n")
            set(per_network_config "${FIL_PER_GENERATED_CONFIG_DIR}/per_vehicle.json")
            file(WRITE "${per_network_config}" "${per_network_json}")
            add_test(
                NAME fil.per.run_network_20ms
                COMMAND ${CMAKE_COMMAND}
                    "-DFIL_EXECUTABLE=$<TARGET_FILE:fil>"
                    "-DFIL_EMULATOR=$<TARGET_PROPERTY:fil,CROSSCOMPILING_EMULATOR>"
                    "-DNETWORK_CONFIG=${per_network_config}"
                    "-DTRACE_FILE=${CMAKE_CURRENT_BINARY_DIR}/per-network-smoke.jsonl"
                    -P "${PROJECT_SOURCE_DIR}/tests/cmake/run_per_network_smoke.cmake"
            )
            set_tests_properties(fil.per.run_network_20ms PROPERTIES
                TIMEOUT 60
                LABELS "per;integration"
            )
        endif()
    endif()
endif()
