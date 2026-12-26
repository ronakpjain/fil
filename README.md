# fil

`fil` is a deterministic ARM emulator and simulation toolkit. It runs firmware
and operating-system images on modeled targets with explicit instruction and
peripheral timing, repeatable scheduling, tracing, and host-side tooling.

| Target | What it runs |
| --- | --- |
| **STM32G4 / Cortex-M4F** | ELF firmware on a modeled STM32G474, single board or deterministic CAN network. |
| **Cortex-M profiles** | MCU configs selecting `cortex-m4`, `cortex-m7`, or `cortex-m33` on the shared Thumb-2 core. |
| **AArch64 Linux** | Uncompressed arm64 `Image` + initramfs/disk on a single-core Cortex-A35/53/55/57/72/76 machine. |
| **Heterogeneous SoCs** | Configurable Cortex-A + Cortex-M topologies over shared RAM, including i.MX 93 and i.MX 8M family profiles. |

FIL is not cycle-accurate hardware. Simulated time is intended for deterministic
regression tests, debugging, and exploration, not hardware performance prediction.

## Highlights

- **Multiple ARM cores.** Cortex-M4F/M7/M33 Thumb-2 execution with FPU and
  exception support; AArch64 execution with MMU, GICv2, timers, PL011, and PSCI.
- **Heterogeneous multicore.** `fil::soc::HeterogeneousMachine` schedules mixed
  Cortex-A and Cortex-M cores in deterministic lockstep over shared memory.
- **RPMsg.** Shared-memory RPMsg transport/endpoint bus plus a native virtio-mmio
  RPMsg device model for guest messaging.
- **STM32G474 peripherals.** RCC, flash interface, GPIO, EXTI/SYSCFG, ADC,
  timers, watchdogs, USART, SPI, DMA/DMAMUX, and three FDCAN controllers.
- **Deterministic networks.** Exact and bounded-skew scheduling over named virtual
  CAN buses with classic CAN and CAN-FD validation.
- **Observation and profiling.** CPU state snapshots, weighted PC hotspots, JIT
  span history, JSONL traces, TUI, and a desktop console.
- **Host execution.** Native JIT with interpreter fallback and optional PGO.

## Requirements

- CMake 3.20+ and a C++20 compiler (GCC, Clang, or AppleClang).
- GoogleTest with its CMake package for the test suite.
- Optional: Ninja and ccache/sccache, Doxygen for `make docs`, raylib 5.5+ for
  the desktop console, and `arm-none-eabi-gcc` only to regenerate STM32 fixtures.
- The Linux boot smoke test also needs `llvm-mc` and `llvm-objcopy`; ext4 image
  tests need `mke2fs` (on macOS: `e2fsprogs`).

CI builds and tests Linux x86-64 and aarch64. Releases also provide a macOS arm64
binary; other host platforms may build from source but are not covered by CI.

## Build and test

The hand-maintained `Makefile` wraps CMake for local development:

```bash
make                 # fast Release build without IPO (build/)
make test            # build and run the hermetic CTest suite
make release         # fully optimized Release build with IPO (build-release/)
./build/fil --help
```

`make` uses Ninja when installed, reuses ccache when available, and enables host
CPU tuning by default. Use `NATIVE=OFF` for a portable binary. Run `make help`
for sanitizer, PGO, documentation, benchmark, and CLI shortcuts. Direct CMake:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DFIL_BUILD_TESTS=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

Prebuilt Linux and macOS binaries with `SHA256SUMS` are on the
[GitHub Releases page](https://github.com/ronakpjain/fil/releases).

## Quick start

### STM32G4 board and network

Run the committed hardware-comparison fixture (no external firmware needed):

```bash
./build/fil run tests/fixtures/config/hardware_compare_board.json --duration 1us
```

Run the bundled sensor firmware as one board or two CAN nodes:

```bash
./build/fil run configs/boards/sensor_node.json --duration 100ms --strict-mmio
./build/fil run configs/networks/sensor_network.json --duration 1s \
  --quantum 1024 --strict-mmio
./build/fil watch configs/boards/sensor_node.json
./build/fil serve configs/boards/sensor_node.json --transport tcp --port 5555
./build/fil debug configs/boards/sensor_node.json
```

`make benchmark` runs the synthetic timing workload. See [CLI options](docs/options.md)
for controls and defaults.

### AArch64 Linux

`fil run` recognizes an uncompressed, little-endian arm64 `Image`. It starts at
EL1 with the MMU off and a generated device tree in `x0`; supply an initramfs
containing `/init` to run userspace.

```bash
./build/fil run Image --cpu cortex-a53 --initrd initramfs.cpio --jit-stats
./build/fil run Image --no-jit --instruction-budget 1000000
./build/fil run Image --duration 1ms --trace-instr --trace boot.jsonl
./build/fil run Image --initrd initramfs.cpio --serial-in - --disk root.img
./build/fil linux --help
```

The `cortex-a35`, `cortex-a53`, `cortex-a55`, `cortex-a57`, `cortex-a72`, and
`cortex-a76` profiles share the A64 engine and expose different CPU IDs,
device-tree strings, and cache geometry. The machine has 512 MiB RAM by default
(`--memory` 64–2048 MiB), GICv2, architectural timers, PSCI over HVC, PL011
serial output and input, and an optional read-only virtio-mmio block device.
`--serial-in FILE` or `-` feeds the PL011 RX FIFO (`-` polls stdin at 1 ms guest
intervals); `--disk RAW` exposes a sector-multiple raw image as `/dev/vda`.

Use a kernel built with 4 KiB pages and built-in device tree, GIC, PL011 console,
virtio_blk, ext4, and initramfs support. `--append` replaces the entire command
line (`earlycon=pl011,0x9000000 console=ttyAMA0 nokaslr` by default). Serial
output goes to stdout; `--trace` cannot overwrite an input. `--trace-instr` emits
JSONL to stderr or `--trace`; `--stop-address` selects single stepping.

To test boot through userspace and shutdown:

```bash
python3 tests/linux/boot.py Image --cpu cortex-a72
python3 tests/linux/boot.py Image --compare
python3 tests/linux/boot.py Image --serial --disk-modules DIR
```

`--disk-modules DIR` points to matching loadable modules (`virtio_mmio`,
`virtio_blk`, `ext4`, `jbd2`, `mbcache`, `crc16`, `crc32c_generic`) for ext4 root
mount tests. Current limits: A64/SIMD/system-register subsets, no AArch32, SMP,
disk writes, network, or STM32 peripheral integration; use trusted guest images.

### Heterogeneous multicore, RPMsg, and MCU profiles

MCU configs select cores with `"cpu": "cortex-m4|cortex-m7|cortex-m33"` for a
single Cortex-M, or a `"cpus"` array for multi-core/heterogeneous topologies:

```json
"cpus": [
  {"name": "a55_0", "profile": "cortex-a55"},
  {"name": "a55_1", "profile": "cortex-a55"},
  {"name": "m33", "profile": "cortex-m33"}
]
```

Committed profiles include `configs/mcus/nxp_imx93.json` (2×A55 + M33),
`nxp_imx8mm.json` (4×A53 + M4), and `nxp_imx8mp.json` (4×A53 + M7).
`fil::soc::HeterogeneousMachine` runs any configured mix in deterministic
lockstep over one shared RAM span; each core keeps its own CPU, MMU, and bus
state. The STM32G4 board runtime remains single-core; heterogeneous configs use
the SoC runtime APIs.

`fil::soc::SharedMemoryRpmsg` and `RpmsgBus` provide RPMsg-compatible shared
memory rings, endpoints, and name service (endpoint 53); `fil::cortexa::VirtioRpmsg`
models the virtio-mmio RPMsg device (id 7). See [RPMsg](docs/rpmsg.md) and
[Configuration](docs/configuration.md).

Cortex-M profiles share the Thumb-2 interpreter and model profile CPUID, M7
cache identification registers, and the M33 ARMv8-M MPU/SAU register interface.
MPU/SAU access enforcement and TrustZone secure-state banking are not modeled.

## Observation, state, and profiling

Run reports, traces, TUI, and GUI share the same CPU-state and profile models.

- **CPU state.** `fil inspect-cpu <config.json> [--board NAME] [--register NAME] [--json]`
  prints grouped registers without executing; `fil run ... --cpu-state` prints
  final state; the debug telnet monitor has `state`; the TUI and GUI use the
  shared formatter and clipboard export.
- **Weighted profiling.** `--profile [--profile-top N]` reports instructions
  attributed to boundary PCs with ELF symbols on Cortex-M (raw PCs on AArch64).
- **JIT spans.** `--jit-spans N` reports the latest native spans (entry/exit PC,
  instructions, cycles, exit reason, idle-fold flag). Boards and AArch64 cores
  retain the last 64 spans; the GUI Profiling view shows them live.
- **JIT counters.** `--jit-stats` prints native/interpreter/folded-idle counters.
- **Live TUI.** `fil tui <config.json>` shows CPU state, throughput, JIT counters,
  hotspots, and recent spans for one board (`--board`, `--frames`, `--refresh-ms`;
  `q` quits, space pauses).
- **Traces.** `--trace FILE` writes JSONL events; `--trace-instr` adds per-instruction
  records. The GUI Profiling sub-view combines state, execution mix, hotspots,
  and JIT spans.

```bash
./build/fil inspect-cpu configs/boards/sensor_node.json
./build/fil run configs/boards/sensor_node.json --duration 10ms --profile --jit-spans 3
./build/fil tui configs/boards/sensor_node.json
```

## Interfaces

| Interface | Purpose |
| --- | --- |
| `run` | Human-readable batch run of a board/network config or AArch64 Image. |
| `watch` | Live terminal monitor with text traces and CAN/ADC/GPIO stdin controls. |
| `serve` | Versioned binary protocol over stdio/TCP (see [Serve protocol](docs/serve_network.md)). |
| `debug` | GDB remote server plus OpenOCD-style telnet monitor for one board. |
| `tui` | Live terminal CPU-state/profiling dashboard. |
| `inspect-config`, `inspect-elf`, `inspect-cpu`, `disasm-window` | Input and state inspection without execution. |
| `compare-stlink` | Physical ST-Link comparison; requires explicit `--flash` to program. |
| `fil-gui` | Optional desktop console (GPIO, ADC, CAN, traces, CPU state, profiling). |

`--trace FILE` writes JSONL events for `run`; `--trace-instr` records individual
instructions. See [Configuration](docs/configuration.md),
[Live monitoring](docs/watch_network.md), [Tracing](docs/tracing.md), and
[Hardware comparison](docs/hardware_comparison.md).

## Desktop console and renders

The optional [raylib console](docs/gui.md) visualizes live GPIO, ADC, CAN, DBC
signals, traces, CPU internals, profiling, and JIT spans. Run `ronq gui` after
building the console with the bundled [STM32G4 sensor firmware](examples/sensor_node/README.md).

![Peripheral console showing the live GPIO pin grid, ADC waveform, and DBC-decoded CAN traffic from the bundled sensor node](docs/images/peripheral-console.png)

Headless renders on the bundled sensor network:

| CPU overview | Pipeline & Code | Exceptions & FPU |
| --- | --- | --- |
| ![CPU overview](docs/images/cpu-overview.png) | ![CPU pipeline and code](docs/images/cpu-pipeline.png) | ![CPU exceptions and FPU](docs/images/cpu-exceptions.png) |
| **Profiling: hotspots and JIT spans** | **Dashboard** | **Protocol trace** |
| ![CPU profiling](docs/images/cpu-profiling.png) | ![Dashboard](docs/images/dashboard.png) | ![Trace](docs/images/trace.png) |
| **CAN** | **Signals** | **Inspect** |
| ![CAN](docs/images/can.png) | ![Signals](docs/images/signals.png) | ![Inspect](docs/images/inspect.png) |

<details>
<summary>ASCII renders: inspect-cpu, run profile, and TUI</summary>

`fil inspect-cpu configs/boards/sensor_node.json`:

```text
board: sensor_node
core: cpu
profile: cortex-m4 (armv7e-m)
state: running
pc: 0x0800011c
[general]
  r0     = 0x00000000  r1     = 0x00000000  r2     = 0x00000000  r3     = 0x00000000
  r4     = 0x00000000  r5     = 0x00000000  r6     = 0x00000000  r7     = 0x00000000
  r8     = 0x00000000  r9     = 0x00000000  r10    = 0x00000000  r11    = 0x00000000
  r12    = 0x00000000
[stack]
  sp     = 0x20004000  lr     = 0x00000000  msp    = 0x20004000  psp    = 0x00000000
[control]
  pc         = 0x0800011c  control    = 0x00000000
[status]
  xpsr         = 0x01000000  primask      = 0x00000000  basepri      = 0x00000000  faultmask    = 0x00000000
```

`fil run configs/boards/sensor_node.json --duration 10ms --profile --profile-top 3 --jit-spans 3`:

```text
    profile: instructions=53351 pcs=26 hotspots=3
    hotspot: 0x08000180 Reset_Handler+0x64  instructions=53316 (99.9%)
    hotspot: 0x0800012a Reset_Handler+0xe  instructions=6 (0.0%)
    hotspot: 0x08000150 Reset_Handler+0x34  instructions=3 (0.0%)
    jit_spans: recent=3
    span:      0x08000172 -> 0x08000176  instructions=1 cycles=1 reason=fallback
    span:      0x0800017a -> 0x0800017c  instructions=1 cycles=1 reason=fallback
    span:      0x0800017e -> 0x0800017e  instructions=53316 cycles=159947 reason=budget folded_idle
```

`fil tui configs/boards/sensor_node.json`:

```text
FIL TUI  board: sensor_node  frame 2/2  time: 5000000 ns  [running]  rate: 5.34 MIPS
symbol: Reset_Handler
jit: compilations=14 executions=17 native=26667 folded_idle=26114 generic=17
hotspots (26 PCs, 26684 instr):
  97.9%  0x08000180 Reset_Handler+0x64  instructions=26116
  2.0%  0x0800017e Reset_Handler+0x62  instructions=534
  0.0%  0x0800012a Reset_Handler+0xe  instructions=6
recent jit spans:
  0x08000172 -> 0x08000176  instructions=1 cycles=1 reason=fallback
  0x0800017a -> 0x0800017c  instructions=1 cycles=1 reason=fallback
  0x0800017e -> 0x0800017e  instructions=516 cycles=1547 reason=budget folded_idle
  0x08000180 -> 0x08000180  instructions=532 cycles=1596 reason=budget
  0x0800017e -> 0x0800017e  instructions=25598 cycles=76794 reason=budget folded_idle
keys: q quit, space pause
```

</details>

## What it models

For STM32G4, each board loads an ELF into a configured STM32G474 memory map,
executes Thumb instructions with Cortex-M4F exceptions, and advances clocked
peripheral events. Networks schedule boards deterministically and connect FDCAN
controllers. Instruction-level pipeline-per-class and flash wait-state timing are
modeled; bus-cycle timing, AHB/APB prescalers, analog behavior, and many register
corners are simplified. See [Architecture](docs/architecture.md),
[instruction coverage](docs/thumb_instruction_coverage.md),
[peripheral coverage](docs/stm32g4_peripheral_coverage.md), and the
[peripheral reference](docs/peripheral/index.md).

Cross-target infrastructure is shared: the memory bus abstraction, event loop,
cycle-to-time conversion, execution limits, JSONL tracing, JIT code storage and
statistics, CPU state snapshots, and profile sampling.

## Performance

Plain `run` enables JIT where supported. The default network scheduler advances
boards in bounded windows, synchronizing shared effects at window boundaries. Use
`--cross-board-window-ns 0` as the exact cross-board reference and `--strict-mmio`
to surface unmodeled register accesses. `make release` uses IPO; default `make`
skips it for fast incremental links.

ADC decimation 1 is the full-fidelity default. `--adc-decimation N` (1–1024) is an
opt-in fidelity tradeoff for continuous ADC scans: only one scan in N produces
samples, DMA, and interrupts. Do not use it for fidelity comparisons.

See [Performance](docs/performance.md) for mechanisms, correctness boundaries,
and the reproducible benchmark procedure. Turn off `--trace-instr` for throughput
measurements; instruction tracing disables native execution.

## Project layout

| Path | Contents |
| --- | --- |
| `include/fil/` | Public interfaces, mirroring `src/` areas. |
| `src/` | Config/ELF loading, Cortex-M/A cores, SoC/RPMsg, memory, STM32G4 peripherals, simulation, debugging, CLI, and GUI. |
| `tests/` | Hermetic unit/CLI tests, synthetic firmware sources, and committed ELF fixtures. |
| `configs/` | Checked-in MCU, board, network, and stimulus configurations. |
| `examples/sensor_node/` | Self-contained STM32G4 sensor firmware and DBC used by the console. |
| `tools/` | Fixture generation, benchmarks, coverage checks, and instruction audit. |
| `docs/` | Architecture, CLI, configuration, peripheral, RPMsg, verification, and performance references. |

## Documentation

| Topic | Reference |
| --- | --- |
| Architecture and command flow | [Architecture](docs/architecture.md) |
| Commands, config, traces | [CLI options](docs/options.md), [Configuration](docs/configuration.md), [Traces](docs/tracing.md) |
| STM32 firmware and hardware | [ELF loading](docs/elf_loading.md), [Memory system](docs/memory_system.md), [Thumb coverage](docs/thumb_instruction_coverage.md), [Peripheral reference](docs/peripheral/index.md) |
| AArch64, multicore, RPMsg | [RPMsg](docs/rpmsg.md), [Performance](docs/performance.md) |
| Live control and debugging | [Peripheral console](docs/gui.md), [Watch](docs/watch_network.md), [Serve protocol](docs/serve_network.md), [VS Code](docs/vscode.md) |
| Verification | [Testing](docs/testing.md), [Hardware comparison](docs/hardware_comparison.md), [Timing model](docs/real_timing_audit.md) |
| Project status and automation | [Roadmap](docs/roadmap.md), [Benchmark CI](docs/benchmark-ci.md) |

With Doxygen installed, `make docs` builds HTML in `docs/html/`.

## Contributing

Build and test changes locally, then open a pull request. See
[CONTRIBUTING.md](CONTRIBUTING.md) for prerequisites, code conventions, test
expectations, and commit guidance. The [testing guide](docs/testing.md) covers
focused CTest runs, sanitizers, coverage, firmware audits, and fixture regeneration.

## License

Project code is released under the [MIT + NO CLAUDE License](LICENSE).
Bundled third-party assets remain under their respective licenses.
