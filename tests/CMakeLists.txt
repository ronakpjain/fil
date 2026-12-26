find_package(GTest CONFIG REQUIRED)

add_executable(fil_tests
    unit/cortexa_bus_test.cpp
    unit/cortexa_devices_test.cpp
    unit/cortexa_fdt_test.cpp
    unit/cortexa_image_test.cpp
    unit/cortexa_integer_test.cpp
    unit/cortexa_jit_test.cpp
    unit/cortexa_mmu_test.cpp
    unit/cortexa_simd_test.cpp
    unit/cortexa_system_test.cpp
    unit/cortexa_transfer_test.cpp
    unit/cortexa_virtio_block_test.cpp
    unit/cortexa_virtio_rpmsg_test.cpp
    unit/cortex_a53_test.cpp
    unit/cortexm_profile_test.cpp
    unit/heterogeneous_machine_test.cpp
    unit/rpmsg_test.cpp
    unit/cpu_profiles_test.cpp
    unit/cpu_state_test.cpp
    unit/profile_test.cpp
    unit/alu_test.cpp
    unit/inline_buffer_test.cpp
    unit/adc_clock_test.cpp
    unit/board_test.cpp
    unit/can_bus_test.cpp
    unit/can_end_to_end_test.cpp
    unit/config_test.cpp
    unit/cortexm_test.cpp
    unit/dbc_test.cpp
    unit/cpu_step_test.cpp
    unit/decoder_test.cpp
    unit/elf_loader_test.cpp
    unit/event_loop_test.cpp
    unit/exceptions_test.cpp
    unit/exti_bank2_event_test.cpp
    unit/fdcan_test.cpp
    unit/crc_test.cpp
    unit/flash_test.cpp
    unit/gdb_server_test.cpp
    unit/gpio_electrical_test.cpp
    unit/hard_float_firmware_test.cpp
    unit/hardware_comparison_test.cpp
    unit/hrtim_test.cpp
    unit/i2c_test.cpp
    unit/live_gdb_test.cpp
    unit/native_jit_unified_test.cpp
    unit/memory_bus_test.cpp
    unit/monitor_test.cpp
    unit/network_protocol_test.cpp
    unit/peripheral_test.cpp
    unit/rcc_clock_test.cpp
    unit/scheduler_tick_test.cpp
    unit/smoke_test.cpp
    unit/spi_timing_test.cpp
    unit/startup_runtime_test.cpp
    unit/stimulus_test.cpp
    unit/stm32g4_test.cpp
    unit/syscfg_features_test.cpp
    unit/timing_test.cpp
    unit/trace_test.cpp
    unit/usart_timing_test.cpp
    unit/watchpoint_test.cpp
    unit/wide_arith_test.cpp
    unit/world_test.cpp
    unit/world_time_test.cpp
)
# The desktop logic modules are independent of raylib; keep their tests in the
# default suite even when the optional client target is disabled.
target_sources(fil_tests PRIVATE
    unit/can_log_test.cpp
    unit/signal_plot_test.cpp
    unit/sim_engine_test.cpp
    unit/thumb_disasm_test.cpp
    unit/trace_search_test.cpp
    ${PROJECT_SOURCE_DIR}/src/gui/can_log.cpp
    ${PROJECT_SOURCE_DIR}/src/gui/signal_plot.cpp
    ${PROJECT_SOURCE_DIR}/src/gui/sim_engine.cpp
    ${PROJECT_SOURCE_DIR}/src/gui/thumb_disasm.cpp
)
target_include_directories(fil_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/src
)
target_link_libraries(fil_tests PRIVATE fil_core GTest::gtest_main)
target_compile_definitions(fil_tests PRIVATE FIL_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
fil_set_project_options(fil_tests)

# Tests validate fil_core behavior; cross-translation-unit inlining only makes
# their link the slowest step of an incremental build. Keep tests non-LTO, but
# drive the linker with the matching LTO flag when fil_core itself was built as
# an LTO archive so the link can consume it.
set_property(TARGET fil_tests PROPERTY
    INTERPROCEDURAL_OPTIMIZATION_RELEASE FALSE
    INTERPROCEDURAL_OPTIMIZATION_RELWITHDEBINFO FALSE
    INTERPROCEDURAL_OPTIMIZATION_MINSIZEREL FALSE
)
if(FIL_IPO_SUPPORTED)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        if(CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 10.1)
            set(FIL_TEST_LTO_LINK_OPTION -flto=auto)
        else()
            set(FIL_TEST_LTO_LINK_OPTION -flto)
        endif()
    elseif(CMAKE_CXX_COMPILER_ID MATCHES "^(AppleClang|Clang)$")
        set(FIL_TEST_LTO_LINK_OPTION -flto=thin)
    endif()
    if(DEFINED FIL_TEST_LTO_LINK_OPTION)
        target_link_options(fil_tests PRIVATE
            "$<$<CONFIG:Release,RelWithDebInfo,MinSizeRel>:${FIL_TEST_LTO_LINK_OPTION}>"
        )
    endif()
endif()

if(FIL_USE_PCH)
    target_compile_options(fil_tests PRIVATE ${FIL_PCH_COMPILE_OPTIONS})
    target_precompile_headers(fil_tests PRIVATE <gtest/gtest.h> ${FIL_PCH_HEADERS})
endif()

if(FIL_PGO_GENERATE)
    # Training runs the instrumented test suite so every fil_core translation
    # unit contributes counters, including cold paths a single CLI workload
    # never reaches. The profile runtime must be linked for the instrumented
    # fil_core objects; the test sources themselves stay uninstrumented.
    target_link_options(fil_tests PRIVATE -fprofile-instr-generate)
endif()

include(GoogleTest)
gtest_discover_tests(fil_tests TEST_PREFIX "fil.")

add_test(NAME fil.cli_help COMMAND fil --help)
set_tests_properties(fil.cli_help PROPERTIES
    PASS_REGULAR_EXPRESSION "deterministic STM32G4 firmware emulator"
)

add_test(NAME fil.cli_smoke
    COMMAND ${CMAKE_COMMAND}
        "-DFIL_EXECUTABLE=$<TARGET_FILE:fil>"
        "-DFIL_EMULATOR=${CMAKE_CROSSCOMPILING_EMULATOR}"
        "-DFIXTURES=${CMAKE_CURRENT_SOURCE_DIR}/fixtures"
        "-DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/cli_smoke"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/cli_smoke.cmake"
)
