# Contributing to fil

`fil` is a deterministic STM32G4 firmware emulator with a hermetic test suite.
Contributions are welcome: bug reports, documentation fixes, new tests, modeled
peripheral behavior, and performance work are all useful.

For a substantial change, open an issue first so the approach can be discussed
before implementation. Small fixes and test additions can go straight to a pull
request.

## Prerequisites

- CMake 3.20+ and a C++20 compiler (GCC, Clang, or AppleClang).
- GoogleTest with its CMake package (`find_package(GTest CONFIG REQUIRED)`).
- Optional: Ninja and ccache/sccache for faster builds, Doxygen for `make docs`,
  raylib 5.5+ for the desktop console, and `arm-none-eabi-gcc` only when
  regenerating committed firmware fixtures.

CI builds and tests Linux x86-64 and aarch64. Release builds also cover macOS
arm64. Windows is not currently tested.

## Build and test

The `Makefile` wraps the canonical CMake build:

```bash
make
make test
```

`make` performs a fast Release build without IPO in `build/`. Use `make release`
for the fully optimized build, or `make test-debug` for a Debug build with
tests. `make help` lists all shortcuts.

Run the required suite before submitting a change. For memory, arithmetic, or
ownership changes, also run the sanitizer build:

```bash
make test-sanitize
```

Focused runs during development use normal CTest filtering. Test names are
prefixed with `fil.`:

```bash
ctest --test-dir build -N
ctest --test-dir build -R 'EventLoop|World' --output-on-failure
ctest --test-dir build -R '^fil\.cli_' --output-on-failure
```

See the [testing guide](docs/testing.md) for sanitizer details, coverage,
external firmware acceptance, and fixture regeneration.

## Code conventions

- Write C++20 without compiler extensions (`CXX_EXTENSIONS OFF`) and use the
  standard library.
- The project enables `-Wall -Wextra -Wpedantic -Wconversion
  -Wsign-conversion`, plus additional Clang diagnostics. Do not introduce new
  warnings.
- Use four-space indentation, same-line braces, `PascalCase` types,
  `camelCase` functions, `snake_case` variables, and `fil::...` namespaces.
- Use fixed-width `<cstdint>` integer types, always `std::`-qualified. Avoid
  bare `int`, `unsigned`, `long`, `short`, and `long long` in declarations,
  parameters, and members; see
  [Type conventions](docs/architecture.md#type-conventions).
- Keep simulation behavior deterministic. Do not depend on wall-clock time,
  process-specific addresses, or nondeterministic container iteration in
  modeled behavior.
- Return typed results and structured faults from library code; let CLI
  handlers choose messages and exit codes.
- Document new public APIs in `include/fil/` with Doxygen comments.

## Tests

- Add unit tests under `tests/unit/` and register the file in
  `tests/CMakeLists.txt`. GoogleTest test names appear as
  `fil.<Suite>.<Case>`.
- Tests in the required suite must be hermetic and deterministic. Use committed
  fixtures or construct inputs directly; do not require external firmware,
  network access, or a physical target.
- Put shared test helpers in `tests/fixture_support.hpp` where practical.
- The CLI smoke test lives in `tests/cmake/cli_smoke.cmake`; update it when
  command dispatch or output contracts change.
- Committed ELF fixtures are regenerated only through `make firmware-tests`
  (alias `make fixtures`), which requires `arm-none-eabi-gcc`. Review binary
  changes carefully and commit them only when their sources changed.
- Optional PER acceptance tests are registered by
  `tests/cmake/register_per_tests.cmake` and are documented in the
  [testing guide](docs/testing.md#external-firmware-acceptance).

## Documentation

- Update the relevant page under `docs/` when behavior, options, configuration,
  or outputs change. Keep the README documentation table in sync when adding a
  page.
- Keep relative links valid, including links between `docs/` pages and the
  README.
- `make docs` generates Doxygen HTML in `docs/html/`; generated output is
  ignored and must not be committed.
- Prefer concrete commands, defaults, and limitations over marketing language.

## Commit messages

Use `type(scope): summary`. Choose a lowercase type and scope, and start the
summary with an imperative verb.

```text
refactor(cpu): share reverse, extend, and bitfield execution
fix(serve): avoid retaining duplicate histories in live sessions
test(jit): share native trace setup and retirement checks
docs(gui): show the updated telemetry workspace
```

Keep each commit to one logical change. Do not commit build trees, JSONL traces,
logs, `.DS_Store`, coverage output, or regenerated documentation.

## Pull requests

- Run `make test`; run `make test-sanitize` for memory- or arithmetic-sensitive
  changes.
- Describe the behavior change, the verification performed, and any intentional
  fidelity tradeoff.
- Link the relevant issue or design discussion.
- Do not add CI steps that reset, flash, or otherwise control physical hardware.
  `compare-stlink` is manual and requires explicit confirmation.
- Keep the required suite independent of external firmware. External images are
  acceptance inputs, never a source of application-specific behavior.

## Reporting bugs

Include the `fil --version` output, host platform and compiler, the exact
command, the configuration and firmware provenance, expected versus actual
behavior, and a JSONL trace when one is available. Do not attach proprietary
firmware or traces without permission.
