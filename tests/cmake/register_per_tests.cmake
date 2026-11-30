# Optional external-firmware acceptance tests (see docs/testing.md).
function(fil_register_per_tests)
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
endfunction()
