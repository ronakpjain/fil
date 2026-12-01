# fil

`fil` runs STM32G4/Cortex-M4F ELF firmware on one board or a deterministic
multi-board CAN network. It models instruction execution and peripheral timing,
but is not cycle-accurate hardware.

## Build and run

Requires CMake 3.20+, a C++20 compiler, and GoogleTest for tests. The default
`make` target is tuned for fast iteration (Ninja when available, ccache when
installed, no IPO); `make release` builds the fully optimized binary.

```bash
make
make test
./build/fil --help
./build/fil run configs/boards/g4_testing.json --duration 100ms --strict-mmio
./build/fil run configs/networks/per_vehicle.json --duration 1s --quantum 1024 --strict-mmio
```

The PER board/network configurations reference external firmware images.
`make benchmark` instead generates synthetic fixtures and requires no external
firmware. Run `make help` for build, sanitizer, PGO, and CLI shortcuts.
See [CLI options](docs/options.md) for commands, controls, and defaults.
For a run that needs no external firmware, try the committed test fixture:

```bash
./build/fil run tests/fixtures/config/hardware_compare_board.json --duration 1us
```

## Peripheral console

The optional [raylib console](docs/gui.md) connects to `fil serve` over TCP.
Arrange the live GPIO pin grid, ADC plot, and CAN traffic panes from the Layout
tab. Change inputs, inject CAN frames, or inspect the full event trace.
Load a DBC per bus to see decoded CAN signals in the console or in `fil watch`.
In the console, filter and hold CAN traffic, copy it as CSV, or plot decoded
signals together on a shared simulated-time cursor.
After building the console, run `ronq gui` to launch it with the bundled
[STM32G4 sensor firmware](examples/sensor_node/README.md).

![Peripheral console showing the live GPIO pin grid, ADC waveform, and DBC-decoded CAN traffic from the bundled sensor node](docs/images/peripheral-console.webp)

## Documentation

| Topic | Reference |
| --- | --- |
| Source layout, command flow, CPU and scheduler boundaries | [Architecture](docs/architecture.md) |
| Commands, inputs, and output | [CLI options](docs/options.md), [Configuration](docs/configuration.md), [Traces](docs/tracing.md) |
| Firmware loading and modeled hardware | [ELF loading](docs/elf_loading.md), [Memory system](docs/memory_system.md), [Thumb coverage](docs/thumb_instruction_coverage.md), [Peripheral reference](docs/peripheral/index.md) |
| Live control and debugging | [Peripheral console](docs/gui.md), [Watch](docs/watch_network.md), [Serve protocol](docs/serve_network.md), [GDB options](docs/options.md), [VS Code](docs/vscode.md) |
| Verification and performance | [Testing](docs/testing.md), [Hardware comparison](docs/hardware_comparison.md), [Timing model](docs/real_timing_audit.md), [Performance](docs/performance.md) |

With Doxygen installed, `make docs` builds the HTML reference in `docs/html/`.

## Model and interfaces

Each board loads an ELF image into a configured STM32G474 memory map, executes
Thumb instructions with Cortex-M4F exceptions, and advances clocked peripheral
events. A network schedules boards in deterministic order and connects their
FDCAN controllers. Unsupported instructions fail explicitly; not all hardware
and timing effects are modeled. See [Architecture](docs/architecture.md),
[instruction coverage](docs/thumb_instruction_coverage.md), and
[peripheral coverage](docs/stm32g4_peripheral_coverage.md) for the support boundary.
The [peripheral reference](docs/peripheral/index.md) describes each modeled
device's behavior, usage, and limitations.

`run` executes either a board or network config as a human-readable batch job;
`watch` is the human-facing live monitor with text traces and CAN/ADC/GPIO stdin
controls. `serve` is the interprocess counterpart: it carries a documented,
versioned binary protocol over stdio or TCP. See [Live monitoring](docs/watch_network.md) and [the binary
protocol](docs/serve_network.md). `debug` serves the GDB remote serial
protocol over TCP for one board (including `debug NETWORK --board NAME`), so
`arm-none-eabi-gdb` can attach with
`target remote`, set breakpoints, step, and inspect registers and memory; it
also serves an OpenOCD-style telnet monitor (`mdw`/`mdh`/`mdb`, `regs`,
`info`) that reads memory without halting or perturbing a running target.
`--trace FILE` writes JSONL events for `run`;
`--trace-instr` records individual instructions. `inspect-config`, `inspect-elf`, and
`disasm-window` inspect inputs.
`compare-stlink` requires an attached ST-Link and controls/resets the physical
target; flashing requires explicit `--flash`. See [Configuration](docs/configuration.md),
[Live monitoring](docs/watch_network.md), [the binary network protocol](docs/serve_network.md),
[Tracing](docs/tracing.md), and [Hardware comparison](docs/hardware_comparison.md)
for contracts and safety.

## Performance

Our recommended baseline is Release + supported IPO, automatic JIT, eligible
guarded RAM capsules, and ADC decimation 1. Plain `run` uses the
validated fast path without enabling flags. JIT and eligible guarded RAM
capsules are automatic. Diagnostic modes such as instruction tracing and spin
detection safely
fall back from optimizations when needed. Use strict MMIO for validation; the
compatibility CLI default is lenient. Experimental scheduler implementations
remain internal APIs, not CLI modes.

The default run is intended to preserve modeled instruction, event, and peripheral
behavior, but RAM-capsule replay on network commands is not yet verified cycle-exact
against the non-capsule path on real firmware; see the known issue in
[Performance](docs/performance.md).
Prepared instruction blocks, bounded scheduler bursts, and eligible
guarded RAM capsules on network commands reduce host overhead.
`make release` uses IPO when supported; the default `make` build skips IPO so
incremental links stay fast. Makefile builds also enable host CPU
tuning by default; use `NATIVE=OFF` for portable binaries. Optional `make pgo`
trains on a representative workload and retains the same CPU-tuning setting.

ADC decimation 1 is the full-fidelity default. `--adc-decimation N` (1–1024)
is an **opt-in fidelity tradeoff** for continuous ADC scans: only one scan in N
produces samples, DMA, and interrupts.
It can accelerate ADC-heavy workloads but changes firmware-visible behavior.
Do not use it for fidelity comparisons.

See [Performance](docs/performance.md) for the mechanisms, correctness boundaries,
and reproducible benchmark procedure. Turn off `--trace-instr` for throughput
measurements; instruction tracing intentionally disables native execution.
