# fil

`fil` is a deterministic STM32G4 firmware emulator. It runs unmodified
Cortex-M4F ELF images on a modeled STM32G474, either as one board or as a
deterministic multi-board CAN network. Instruction execution and peripheral
timing are modeled explicitly; `fil` is not cycle-accurate hardware.

Use it to test firmware logic, peripheral drivers, and inter-board CAN behavior
on a host without a physical target, or to reproduce a failure with a known
simulated-time trace.

## Highlights

- **Cortex-M4F execution.** Thumb-16/32 decode and execution, FPU state,
  SysTick, NVIC, DWT, and exception entry/return.
- **STM32G474 peripherals.** RCC, flash interface, GPIO, EXTI/SYSCFG, ADC,
  timers, watchdogs, USART, SPI, DMA/DMAMUX, and three FDCAN controllers.
- **Deterministic networks.** Exact and bounded-skew multi-board scheduling over
  named virtual CAN buses, with classic CAN and CAN-FD validation.
- **Repeatable observation.** Human-readable run reports and optional JSONL
  traces carrying simulated timestamps and monotonic sequence numbers.
- **Live and remote interfaces.** `watch` for terminal control, `serve` for a
  versioned binary protocol over stdio/TCP, and `debug` for GDB and an
  OpenOCD-style telnet monitor.
- **Fast host execution.** Automatic native JIT and optional PGO, with
  checked execution for unsupported operations and diagnostic modes.
- **Optional desktop console.** A raylib client for live GPIO, ADC, CAN, DBC
  decoding, signal plots, and trace inspection.

## Requirements

- CMake 3.20 or newer and a C++20 compiler (GCC, Clang, or AppleClang).
- GoogleTest with its CMake package for the test suite.
- Optional: Ninja and ccache/sccache for faster builds, Doxygen for `make docs`,
  raylib 5.5+ for the desktop console, and `arm-none-eabi-gcc` only when
  regenerating committed firmware fixtures.

CI builds and tests Linux x86-64 and aarch64. Releases also provide a macOS
arm64 binary; other host platforms may build from source but are not covered by
CI.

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
for sanitizer, PGO, documentation, benchmark, and CLI shortcuts.

To build and test directly with CMake:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DFIL_BUILD_TESTS=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

Prebuilt Linux and macOS binaries, with `SHA256SUMS`, are available on the
[GitHub Releases page](https://github.com/ronakpjain/fil/releases).

## Quick start

Run the committed hardware-comparison fixture; it needs no external firmware:

```bash
./build/fil run tests/fixtures/config/hardware_compare_board.json --duration 1us
```

Run the bundled sensor firmware as a standalone board or as two nodes on a CAN
network:

```bash
./build/fil run configs/boards/sensor_node.json --duration 100ms --strict-mmio
./build/fil run configs/networks/sensor_network.json --duration 1s \
  --quantum 1024 --strict-mmio
```

Both examples use the committed sensor ELF. `make benchmark` runs the synthetic
timing workload. See [CLI options](docs/options.md) for commands, controls, and
defaults.

Watch a live network, serve it over TCP, or attach a debugger:

```bash
./build/fil inspect-cpu configs/boards/sensor_node.json
./build/fil run configs/boards/sensor_node.json --duration 10ms --profile
./build/fil tui configs/boards/sensor_node.json
./build/fil watch configs/boards/sensor_node.json
./build/fil serve configs/boards/sensor_node.json --transport tcp --port 5555
./build/fil debug configs/boards/sensor_node.json
```

## Experimental AArch64 Linux runtime

`fil run` recognizes an uncompressed, little-endian arm64 `Image` and uses FIL's
single-core machine. It starts at EL1 with the MMU off and a generated device
tree in `x0`. Supply an initramfs containing `/init` to run userspace.

```sh
build/fil run Image --cpu cortex-a53 --initrd initramfs.cpio --jit-stats
build/fil run Image --no-jit --instruction-budget 1000000
build/fil run Image --duration 1ms --trace-instr --trace boot.jsonl
build/fil run Image --initrd initramfs.cpio --serial-in - --disk root.img
build/fil linux --help
```

The `cortex-a35`, `cortex-a53`, `cortex-a55`, `cortex-a57`, `cortex-a72`, and
`cortex-a76` profiles share an A64 instruction engine and expose different CPU
IDs, device-tree compatibility strings and cache geometry. The Cortex-M profiles
`cortex-m4` (default), `cortex-m7`, and `cortex-m33` are selected by the `"cpu"`
field in the MCU config file. They keep the Thumb-2
interpreter shared and model profile CPUID, M7 cache identification registers,
and the M33 ARMv8-M MPU/SAU register interface; MPU/SAU access enforcement and
TrustZone secure-state banking are not modeled. The
machine has 512 MiB of RAM by default (`--memory` takes 64–2048 MiB), a
GICv2, architectural timers, PSCI over HVC, PL011 serial console and input,
and an optional read-only virtio-mmio block device. `--serial-in FILE` or
`-` feeds host bytes into the PL011 RX FIFO; `-` polls stdin at 1 ms guest
time intervals. `--disk RAW` exposes a sector-multiple raw image as `/dev/vda`.
Use a kernel built with 4 KiB pages and built-in device tree, GIC, PL011
console, virtio_blk, ext4, and initramfs support. `--append` replaces the
entire command line:
`earlycon=pl011,0x9000000 console=ttyAMA0 nokaslr`.

MCU configs can describe a CPU topology with a `cpus` array instead of the
single `cpu` field. `configs/mcus/nxp_imx93.json` models a heterogeneous
2× Cortex-A55 + Cortex-M33 SoC. `fil::soc::HeterogeneousMachine` runs any such
mix in deterministic lockstep over shared RAM; each core keeps its own CPU,
MMU, and bus state. `fil::soc::SharedMemoryRpmsg` and `RpmsgBus` add
RPMsg-compatible endpoint messaging and name service over that shared memory
(see [RPMsg](docs/rpmsg.md)). The existing STM32G4 board remains single-core.

The M4 and AArch64 boards share FIL's memory bus, event loop, cycle-to-time
conversion, execution limits, breakpoint checks, JSONL tracing, JIT code
storage and statistics. AArch64 virtual addresses translate to a physical
map below 4 GiB. The native A64 backend handles hot sequences of immediate
adds, subtracts and wide moves on arm64 and x86-64 hosts. Other instructions
use the interpreter. The AArch64
model charges one 24 MHz tick per instruction and can advance to the next timer
on WFI. Serial output goes to stdout, and `--trace` cannot overwrite an input
file. `--trace-instr` streams JSONL to stderr or the `--trace` file.
`--stop-address` and instruction tracing select single stepping. A budget or
address stop prints the instruction count and PC; it does not imply Linux
finished booting. `--jit-stats` includes the number of instructions executed
by native blocks.

To test boot through userspace and shutdown, supply a kernel and install
`llvm-mc` and `llvm-objcopy`. The test builds a temporary static `/init`
and initramfs, then checks the serial output for the PID 1 and poweroff messages.

```sh
python3 tests/linux/boot.py Image --cpu cortex-a72
python3 tests/linux/boot.py Image --compare
python3 tests/linux/boot.py Image --serial --disk-modules DIR
```

On macOS, `mke2fs` comes from `e2fsprogs` (`/opt/homebrew/opt/e2fsprogs/sbin`).
`--disk-modules DIR` points to matching loadable kernel modules (`virtio_mmio`,
`virtio_blk`, `ext4`, `jbd2`, `mbcache`, `crc16`, `crc32c_generic`) for testing
ext4 root mounts; the ext4 tools are only needed for that test.

This runtime is experimental. It implements a subset of A64, SIMD, floating
point and system registers. It has no AArch32 mode, SMP, disk writes, network,
or STM32 peripheral integration. It does not model
pipeline timing or cache latency. Use trusted guest images only.

## What it models

Each board loads an ELF image into a configured STM32G474 memory map, executes
Thumb instructions with Cortex-M4F exceptions, and advances clocked peripheral
events. A network schedules boards in deterministic order and connects their
FDCAN controllers. Unsupported instructions fail explicitly; not all hardware
and timing effects are modeled.

The fidelity boundary is deliberate: instruction-level pipeline-per-class and
flash wait-state timing are modeled, but bus-cycle timing, AHB/APB prescalers,
analog behavior, and many register corners are simplified. Simulated time is
intended for deterministic regression tests, not hardware performance
prediction. See [Architecture](docs/architecture.md),
[instruction coverage](docs/thumb_instruction_coverage.md), and
[peripheral coverage](docs/stm32g4_peripheral_coverage.md). The
[peripheral reference](docs/peripheral/index.md) describes each modeled
device's behavior, usage, and limitations.

## Interfaces

`run` executes a board or network config as a human-readable batch job. `watch`
is the human-facing live monitor with text traces and CAN/ADC/GPIO stdin
controls. `serve` is the interprocess counterpart: it carries a documented,
versioned binary protocol over stdio or TCP. `debug` serves the GDB remote
serial protocol over TCP for one board (including `debug NETWORK --board NAME`),
so `arm-none-eabi-gdb` can attach with `target remote`, set breakpoints, step,
and inspect registers and memory. It also serves an OpenOCD-style telnet monitor
(`mdw`/`mdh`/`mdb`, `regs`, `info`) that reads memory without halting a running
target.

`--trace FILE` writes JSONL events for `run`; `--trace-instr` records individual
instructions. `inspect-config`, `inspect-elf`, and `disasm-window` inspect
inputs. `compare-stlink` requires an attached ST-Link and controls/resets the
physical target; flashing requires explicit `--flash`. See
[Configuration](docs/configuration.md), [Live monitoring](docs/watch_network.md),
[the binary network protocol](docs/serve_network.md), [Tracing](docs/tracing.md),
and [Hardware comparison](docs/hardware_comparison.md) for contracts and safety.

## Peripheral console

The optional [raylib console](docs/gui.md) connects to `fil serve` over TCP.
Arrange the live GPIO pin grid, ADC plot, and CAN traffic panes from the Layout
tab. Change inputs, inject CAN frames, or inspect the full event trace. Load a
DBC per bus to see decoded CAN signals in the console or in `fil watch`. In the
console, filter and hold CAN traffic, copy it as CSV, or plot decoded signals
together on a shared simulated-time cursor. Press **6** to inspect a board's
CPU registers or search peripheral registers. Press **Space** to pause the
network at a simulation boundary and compare values across boards.

After building the console, run `ronq gui` to launch it with the bundled
[STM32G4 sensor firmware](examples/sensor_node/README.md).

![Peripheral console showing the live GPIO pin grid, ADC waveform, and DBC-decoded CAN traffic from the bundled sensor node](docs/images/peripheral-console.webp)

## Screenshots and terminal renders

Headless renders of the console on the bundled sensor network:

| CPU overview | Pipeline & Code | Exceptions & FPU |
| --- | --- | --- |
| ![CPU overview](docs/images/cpu-overview.webp) | ![CPU pipeline and code](docs/images/cpu-pipeline.webp) | ![CPU exceptions and FPU](docs/images/cpu-exceptions.webp) |
| **Profiling: hotspots and JIT spans** | **Dashboard** | **Protocol trace** |
| ![CPU profiling](docs/images/cpu-profiling.webp) | ![Dashboard](docs/images/dashboard.webp) | ![Trace](docs/images/trace.webp) |
| **CAN** | **Signals** | **Inspect** |
| ![CAN](docs/images/can.webp) | ![Signals](docs/images/signals.webp) | ![Inspect](docs/images/inspect.webp) |

Automated CPU-state inspection (`fil inspect-cpu configs/boards/sensor_node.json`):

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

Run report with profile and observed JIT spans
(`fil run configs/boards/sensor_node.json --duration 10ms --profile --profile-top 3 --jit-spans 3`):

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

Live TUI dashboard (`fil tui configs/boards/sensor_node.json`), showing CPU state,
weighted hotspots, and recent JIT spans:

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

## Performance

Plain `run` enables JIT where supported. The default network scheduler advances
boards in bounded windows, with shared effects synchronized at window
boundaries. Use `--cross-board-window-ns 0` as the reference for cross-board
timing comparisons and `--strict-mmio` to surface unmodeled register accesses.
`make release` uses IPO when supported; the default `make` build skips it to
keep incremental links fast.

ADC decimation 1 is the full-fidelity default. `--adc-decimation N` (1–1024) is
an **opt-in fidelity tradeoff** for continuous ADC scans: only one scan in N
produces samples, DMA, and interrupts. It can accelerate ADC-heavy workloads but
changes firmware-visible behavior. Do not use it for fidelity comparisons.

See [Performance](docs/performance.md) for mechanisms, correctness boundaries,
and the reproducible benchmark procedure. Turn off `--trace-instr` for
throughput measurements; instruction tracing intentionally disables native
execution.

## Project layout

| Path | Contents |
| --- | --- |
| `include/fil/` | Public library interfaces, mirroring the implementation areas in `src/`. |
| `src/` | Config/ELF loading, CPU and exception models, memory, STM32G4 peripherals, simulation, debugging, and CLI. |
| `tests/` | Hermetic unit and CLI tests, synthetic firmware sources, and committed ELF fixtures. |
| `configs/` | Checked-in MCU, board, network, and stimulus configurations. |
| `examples/sensor_node/` | Self-contained STM32G4 sensor firmware and DBC used by the desktop console. |
| `tools/` | Fixture generation, benchmarks, peripheral coverage checks, and the standalone instruction audit. |
| `docs/` | Architecture, CLI, configuration, peripheral, verification, and performance references. |

## Documentation

| Topic | Reference |
| --- | --- |
| Source layout, command flow, CPU and scheduler boundaries | [Architecture](docs/architecture.md) |
| Commands, inputs, and output | [CLI options](docs/options.md), [Configuration](docs/configuration.md), [Traces](docs/tracing.md) |
| Firmware loading and modeled hardware | [ELF loading](docs/elf_loading.md), [Memory system](docs/memory_system.md), [Thumb coverage](docs/thumb_instruction_coverage.md), [Peripheral reference](docs/peripheral/index.md) |
| Live control and debugging | [Peripheral console](docs/gui.md), [Watch](docs/watch_network.md), [Serve protocol](docs/serve_network.md), [GDB options](docs/options.md), [VS Code](docs/vscode.md) |
| Verification and performance | [Testing](docs/testing.md), [Hardware comparison](docs/hardware_comparison.md), [Timing model](docs/real_timing_audit.md), [Performance](docs/performance.md) |
| Project status and automation | [Roadmap](docs/roadmap.md), [Benchmark CI](docs/benchmark-ci.md) |

With Doxygen installed, `make docs` builds the HTML reference in `docs/html/`.

## Contributing

Build and test changes locally, then open a pull request. See
[CONTRIBUTING.md](CONTRIBUTING.md) for prerequisites, code conventions, test
expectations, and commit guidance. The [testing guide](docs/testing.md) covers
focused CTest runs, sanitizers, coverage, firmware instruction audits, and
fixture regeneration.

## License

Project code is released under the [MIT + NO CLAUDE License](LICENSE).
Bundled third-party assets remain under their respective licenses.
