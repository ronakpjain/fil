cmake_minimum_required(VERSION 3.20)

# Use real subprocesses so the same test covers streams, exit codes, and serve's stdin EOF.
file(MAKE_DIRECTORY "${WORK_DIR}")
file(WRITE "${WORK_DIR}/empty" "")
set(board "${FIXTURES}/config/hardware_compare_board.json")
set(network "${FIXTURES}/config/cli_smoke_network.json")
set(trace "${WORK_DIR}/trace.jsonl")

function(check_cli expected_code stdout_pattern stderr_pattern)
    execute_process(
        COMMAND ${FIL_EMULATOR} "${FIL_EXECUTABLE}" ${ARGN}
        INPUT_FILE "${WORK_DIR}/empty"
        RESULT_VARIABLE code
        OUTPUT_VARIABLE stdout
        ERROR_VARIABLE stderr
        TIMEOUT 10
    )
    if(NOT "${code}" STREQUAL "${expected_code}"
       OR NOT stdout MATCHES "${stdout_pattern}"
       OR NOT stderr MATCHES "${stderr_pattern}")
        message(FATAL_ERROR
            "fil ${ARGN}: expected exit ${expected_code}, got ${code}\n"
            "Expected stdout /${stdout_pattern}/, got:\n${stdout}\n"
            "Expected stderr /${stderr_pattern}/, got:\n${stderr}")
    endif()
endfunction()

check_cli(0 "^0x08000008: 480f +ldr" "^$"
    disasm-window "${FIXTURES}/elf/hardware_compare.elf" --count 1)
check_cli(0 "^board: hardware_compare\n +stop: +time-budget" "^$"
    run "${board}" --duration 1us)
# Option errors take precedence even when the config does not load.
check_cli(2 "^$" "^fil: --duration requires a value" run "${WORK_DIR}/missing.json" --duration)
check_cli(2 "^$" "^fil: --duration is too large" run "${board}" --duration 9999999999999999999m)
file(REMOVE "${trace}")
check_cli(0 "^network: cli_smoke\n +stop: +time-budget" "^$"
    run "${network}" --duration 1us --trace-instr --trace "${trace}")
file(READ "${trace}" trace_jsonl)
if(NOT trace_jsonl MATCHES "\"source\":\"cli_smoke\",\"type\":\"world_start\"")
    message(FATAL_ERROR "Missing world_start in ${trace}")
endif()
check_cli(0 "^watching network hardware_compare\n$" "^$"
    watch "${board}" --duration 1us --no-wall-pacing)
check_cli(2 "^$" "^fil: network debug requires --board NAME" debug "${network}")
check_cli(2 "^$" "^fil: invalid --memory value:" compare-stlink "${board}" --memory nope)

execute_process(
    COMMAND ${FIL_EMULATOR} "${FIL_EXECUTABLE}" serve "${network}"
        --duration 1us --no-wall-pacing
    INPUT_FILE "${WORK_DIR}/empty"
    OUTPUT_FILE "${WORK_DIR}/serve.bin"
    ERROR_VARIABLE serve_error
    RESULT_VARIABLE serve_code
    TIMEOUT 10
)
file(READ "${WORK_DIR}/serve.bin" frames HEX)
# FILN v2: HELLO(cli_smoke, 1 board, 0 buses), then END(1000 ns, duration reached).
string(CONCAT expected_frames
    "46494c4e028000001300000000000000" "0900636c695f736d6f6b650100000000000000"
    "46494c4e028300000c00000000000000" "e80300000000000002000000")
if(NOT "${serve_code}" STREQUAL "0" OR NOT serve_error STREQUAL ""
   OR NOT frames STREQUAL expected_frames)
    message(FATAL_ERROR "serve: exit ${serve_code}, stderr '${serve_error}', wire bytes '${frames}'")
endif()
