# Testing

The required suite is hermetic: it uses committed synthetic Cortex-M4F fixtures and
does not require external firmware or an ARM toolchain. It uses the
installed GoogleTest CMake package; CTest discovers each test case independently.

## Required suite

From the repository root, the hand-maintained Makefile delegates to CMake:

```bash
make
make test
```

The defaults build Release with tests enabled in `build/`. Development builds
skip IPO so incremental links stay fast, use Ninja when it is installed, reuse
ccache when available, and precompile the standard library; `make release`
builds the fully optimized (IPO) binary in `build-release/`. Choose a specific
generator or build directory with `make GENERATOR=Ninja BUILD_DIR=build-ninja`;
`make test` always builds before running CTest. The equivalent direct CMake
workflow is:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DFIL_BUILD_TESTS=ON -DFIL_ENABLE_IPO=OFF
cmake --build build
ctest --test-dir build --output-on-failure
```

The tests cover ELF/config parsing, memory and MMIO faults, Thumb decode/execution,
Cortex-M exceptions, peripheral register behavior, deterministic events and traces,
CAN delivery and stimulus output-window checks, single- and multi-board scheduling, worker rollback, and exact-state
loop observation for spin detection. Firmware fixtures exercise reset, `.data` copying, `.bss` clearing,
hard-float startup, SysTick scheduling, and deterministic breakpoint boundaries.

Run a focused subset during development, then run the full suite:

```bash
ctest --test-dir build -N
ctest --test-dir build -R '^fil\.cli_' --output-on-failure
ctest --test-dir build -R 'World|EventLoop' --output-on-failure
```

`tests/unit/network_protocol_test.cpp` covers frame encoding and incremental
parsing. `fil.cli_smoke` launches the executable with committed fixtures and
checks board and network dispatch, CLI diagnostics, JSONL trace output, and the
byte-exact `serve` handshake and shutdown. It does not start a GDB listener or
contact physical hardware.

## Test layout and adding tests

| Path | Purpose |
| --- | --- |
| `tests/unit/` | GoogleTest cases compiled into `tests/fil_tests` and discovered as individual CTest cases named `fil.<Suite>.<Case>`. |
| `tests/fixture_support.hpp` | Shared helpers for temporary directories, configs, ELF paths, and deterministic board setup. |
| `tests/fixtures/` | Committed board/network configs and synthetic ELF images used by the required suite. |
| `tests/firmware_src/` | Assembly and C sources for the committed ELF fixtures. |
| `tests/cmake/` | CLI smoke script and optional PER test registration/run scripts. |
| `tests/python/` | Standard-library `unittest` regressions for the benchmark tooling. |

To add a unit test, create a file under `tests/unit/` using
`TEST(SuiteName, CaseName)`, include `../fixture_support.hpp` when shared setup
is useful, and add the file to the `add_executable(fil_tests ...)` list in
`tests/CMakeLists.txt`. Tests receive `FIL_SOURCE_DIR` as a compile definition,
so they can locate committed configs and ELF fixtures without depending on the
working directory.

The benchmark accounting tests use only the Python standard library and are not
part of CTest:

```bash
python3 -B -m unittest discover -s tests/python
```

## Sanitizers

Use the isolated Debug ASan+UBSan build and test targets:

```bash
make test-sanitize
```

The output is in `build-sanitize/`. To use only one sanitizer or change the
configuration, pass `ASAN=ON UBSAN=OFF` (or the inverse) to the regular targets,
for example `make BUILD_DIR=build-asan BUILD_TYPE=Debug IPO=OFF ASAN=ON test`.
IPO and PGO are disabled for sanitizer builds.

## Source coverage

Clang can produce a local line/branch report without changing project files:

```bash
cmake -S . -B build-coverage -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug \
  -DFIL_BUILD_TESTS=ON \
  -DFIL_BUILD_DOCS=OFF \
  -DFIL_ENABLE_IPO=OFF \
  -DCMAKE_CXX_FLAGS='-fprofile-instr-generate -fcoverage-mapping' \
  -DCMAKE_EXE_LINKER_FLAGS='-fprofile-instr-generate'
cmake --build build-coverage

rm -f /tmp/fil-*.profraw /tmp/fil.profdata
LLVM_PROFILE_FILE='/tmp/fil-%p.profraw' \
  ctest --test-dir build-coverage --output-on-failure
llvm-profdata merge -sparse /tmp/fil-*.profraw -o /tmp/fil.profdata
llvm-cov report \
  ./build-coverage/tests/fil_tests \
  ./build-coverage/fil \
  -instr-profile=/tmp/fil.profdata \
  -ignore-filename-regex='(/tests/|/usr/|/Library/|/opt/homebrew/)'
```

On macOS, prefix the LLVM tools with `xcrun`. Coverage percentages are diagnostic,
not a release gate; prioritize deterministic behavior and boundary cases over tests
that only execute lines.

The hermetic suite is not a substitute for running representative firmware:
changes to native or reversible CPU execution may only exercise some paths in
the external acceptance runs. Compare stop reasons, traces, and timing against
a known-good build when changing those paths.

## Physical hardware comparison

The hermetic suite exercises the ST-Link orchestration through a fake OpenOCD
process. A real STM32G47x/G48x comparison is always manual because it resets and
controls the attached target and can optionally rewrite flash. The explicit
`make compare-stlink CONFIRM_STLINK=YES` target requires the confirmation variable;
`--flash` is never passed unless explicitly included in `COMPARE_ARGS`. See
[Hardware comparison](hardware_comparison.md) for the probe fixture and command.

## External firmware acceptance

External firmware checks are opt-in. Point the Makefile at the directory containing
the expected board output directories (and use a separate build directory):

```bash
make test-per BUILD_DIR=build-per \
  PER_FIRMWARE_DIR=/absolute/path/to/firmware/output
```

This configures/builds first, then runs CTest's `per` label. Optional tests are
registered in `tests/cmake/register_per_tests.cmake` when
`FIL_PER_FIRMWARE_DIR` is set. Generated configurations go in `per-smoke-configs/`
in the build tree, leaving the checked-in configurations untouched. Tests are
registered only for firmware files that exist; the full network test requires
all configured non-test board images. `CTEST_ARGS='-LE long'` skips the longer
integration case.

CMake adds ELF inspection, strict-MMIO board smoke runs, a one-second MCU-test
image run, and the CAN network test when the required files exist. Stimulus `expect` entries can assert firmware-originated CAN output within inclusive simulated-time windows. The network
test verifies firmware-originated transmit and receive records in a generated JSONL
trace. Use `-L per -LE long` for the short subset.

To register `fil.per.audit_instructions`, configure with
`-DFIL_ENABLE_PER_INSTRUCTION_AUDIT=ON` and all seven board images available. It
requires Bash, `jq`, and `arm-none-eabi-objdump`. The audit compares disassembly
boundaries, raw encodings, instruction widths, and decoder support. Its JSON
report records input hashes and tool versions so results remain tied to exact
artifacts.

## Regenerating firmware fixtures

The ARM GNU toolchain is needed only when changing fixture sources. The explicit
`make firmware-tests` (alias `make fixtures`) target rewrites committed ELF files;
review and commit those binaries only when their source changes are intentional:

```bash
make firmware-tests
make test
```

Normal test runs use the committed fixtures and remain independent of the
cross-compiler.
