# Architecture

`fil` is a multi-target deterministic ARM emulator. It separates target-neutral
core and runtime services from target models: STM32G4 boards, an AArch64 Linux
machine, and heterogeneous Cortex-A/Cortex-M SoCs. Behavior comes from ELF or
image contents, configuration, architectural state, and modeled register
accesses. The emulator does not dispatch on application symbols, task names, or
source paths.

## Components

```text
CLI
 |-- strict JSON config ---- MCU, board, and network values
 |-- ELF32 ARM loader ------ segments, vectors, symbols, ABI attributes
 |
 +-- Board
     |-- MemoryBus --------- flash, SRAM, CCM SRAM, aliases, MMIO windows
     |-- CortexM4 ---------- Thumb fetch, decode, execute, CPU state
     |-- SystemControl ----- SysTick, NVIC, SCB, DWT, CoreDebug/FPU control
     |-- ExceptionController -- stacking, vectoring, EXC_RETURN
     |-- Stm32G4 ----------- routed register-level peripherals
     |-- EventLoop --------- deterministic simulated-time callbacks
     +-- TraceRecorder ----- ordered JSONL records

World
 |-- shared EventLoop and TraceRecorder
 |-- exact or bounded-window Board scheduling
 +-- named VirtualCanBus instances connecting FDCAN nodes
```

The CLI adapts command-line input to library APIs. Lower layers return typed results
and structured faults; the command handler decides what to report and which exit
code to return.

## Source layout

| Path | Responsibility |
| --- | --- |
| `include/fil/` | Library interfaces; directory names mirror implementation areas in `src/`. |
| `src/config/`, `src/elf/` | Validate configuration and load ELF segments, symbols, and metadata. |
| `src/sim/` | `Board` wires a CPU, memory, and devices. `World` owns shared time, inter-board buses, and network scheduling. `EventLoop`, stimuli, and traces live here. |
| `src/cpu/`, `src/cortexm/` | Thumb decode and execution, JIT backends, Cortex-M system registers, and exception entry/return. `src/cpu/cortex_a53.cpp` and `src/cortexa/` implement AArch64 cores, MMU, GICv2/PL011, device tree, and Linux boot. |
| `src/soc/` | Multi-core SoC runtime (`HeterogeneousMachine`) and shared-memory RPMsg transport (`SharedMemoryRpmsg`, `RpmsgBus`). |
| `src/mem/`, `src/stm32g4/`, `src/devices/` | Address resolution and MMIO routing, STM32G4 register models, and external devices such as the virtual CAN bus. |
| `src/debug/`, `src/hardware/` | Emulated GDB/telnet targets and physical ST-Link comparisons, respectively. |
| `tests/`, `tools/` | Host tests and synthetic firmware fixtures; tooling for fixture generation, benchmarks, and firmware audits. |

### Native execution

`src/cpu/jit_engine.hpp` publishes generated code through `CodeArena`, calls
the host entry point with the guest's context, and counts compilations,
executions, emitted bytes and retired instructions. Cortex-M and Cortex-A use
the same exit reasons and retain their last 64 native spans in execution order.

- Thumb appends linked regions behind a dispatcher. Changes to the executable
  memory generation or flash timing invalidate the image.
- A64 replaces individual blocks and compares the cached source bytes on each
  hit. A block can end in a conditional branch. The caller bounds execution by
  the current page, instruction budget, scheduled events and timer or UART deadlines
  when IRQs are unmasked. The next step checks pending interrupts before fetching.

### Command flow

`src/main.cpp` passes arguments and output streams to `fil::cli::run` in
`src/cli/cli.cpp`, which owns help and dispatch. The handlers declared in the
private `src/cli/commands.hpp` choose options, call the simulation or inspection
APIs, and translate results into CLI exit codes.

| File in `src/cli/` | Owns |
| --- | --- |
| `inspect.cpp` | `inspect-config`, `inspect-elf`, and `disasm-window`; no simulated execution. |
| `run_board.cpp`, `run_network.cpp` | Batch execution of a single `Board` or a `World`. `run_report.cpp` formats shared report fields; network-specific expectations are reported by `run_network.cpp`. |
| `live_network.cpp` | Shared `watch`/`serve` session: load a world, advance it in slices, poll stdin, pace wall time, and route trace records. Handles the human-readable `watch` controls. |
| `network_protocol.cpp`, `serve_protocol.cpp` | Fixed wire framing and incremental decoding in the first; payload encoding, request validation, and device calls in the second. Neither drives the run loop. |
| `debug.cpp`, `compare_stlink.cpp` | Adapt CLI arguments to the emulated debug server or the physical-hardware comparison API. |
| `arguments.cpp`, `network_setup.cpp` | Shared option parsing, one-board network wrapping, world initialization, stimulus scheduling, and expectation trace selection. |

`run` tries board and network config types before choosing a handler. If neither
loads, board-option diagnostics still take precedence over the config error.
`watch` and `serve` instead wrap a valid board config in a `World`, so they use
network scheduling and live-run limits even for one board. See [CLI options](options.md)
for flag defaults and [the wire protocol](serve_network.md) for byte-level behavior.

## Loading and memory

The ELF loader accepts ELF32 little-endian ARM executables and keeps physical load
addresses separate from runtime virtual addresses. Startup validates a 128-byte
aligned vector base, an aligned initial MSP in writable memory, a Thumb reset vector,
and an executable reset target.

The STM32G474 map contains:

- configured flash and a boot alias at `0x00000000`;
- SRAM and CCM SRAM from the MCU config;
- read-only system memory at `0x1fff0000`;
- the STM32 peripheral aperture at `0x40000000..0x5fffffff`; and
- the Cortex-M system window at `0xe0000000..0xe00fffff`.

`MemoryBus` enforces range and permission checks and includes access type and PC in
faults. MMIO accesses retain their original width and are routed once. Lenient mode
returns zero and aggregates addresses outside known peripheral blocks;
`--strict-mmio` turns those accesses into faults.

See [ELF loading](elf_loading.md) and [Memory system](memory_system.md).

## CPU and exceptions

`CortexM4` owns integer registers, xPSR/IT state, MSP/PSP, mask registers, and 32
single-precision FP slots. Each step fetches one 16- or 32-bit Thumb instruction,
decodes it through non-overlapping mask/value tables, executes it, and returns a
stable result.

At each instruction boundary, `Board` consumes SVC and EXC_RETURN markers and then
checks SysTick, PendSV, and enabled NVIC interrupts. `ExceptionController` stacks or
restores basic and extended FP frames, selects MSP or PSP, vectors through VTOR, and
tracks nested exceptions. Unsupported encodings and invalid state stop with
structured diagnostics.

See [Thumb instruction coverage](thumb_instruction_coverage.md).

## Peripherals and external devices

`Stm32G4` owns stable register-device instances at STM32G474 addresses. The model
covers startup clocks and flash state, GPIO, serial data paths, timers, ADC, DMA,
watchdogs, and three FDCAN controllers with message RAM. Peripheral callbacks drive
level-sensitive NVIC inputs through `SystemControl`; shared IRQ sources are ORed.
Exception return re-pends a still-asserted source, while resuming a preempted handler
preserves any separately latched pending interrupt.

Board configuration supplies deterministic GPIO levels, USART input/output, ADC
sources, and SPI devices. ADC inputs are sampled at simulated conversion-completion
time. `VirtualCanBus` validates classic CAN and CAN-FD frames. Its default
`timed` mode admits bounded sender queues and schedules classic-CAN arbitration/SOF/EOF and
intermission boundaries on the shared event loop; firmware TX completion is
reported only at EOF. Explicit `immediate` mode delivers synchronously in
attachment order. The timed model arbitrates sender-head frames by the classic CAN identifier
arbitration field, rejects CAN-FD timing, and leaves same-ID error/retry and
ACK/error behavior idealized. See
[CAN and FDCAN](peripheral/can.md).

See [STM32G4 peripheral coverage](stm32g4_peripheral_coverage.md) for modeled
semantics and intentional gaps.

## Time and deterministic scheduling

Each instruction costs its documented Cortex-M4 pipeline cycles plus any
STM32G4 flash fetch stall (see [Real timing audit](real_timing_audit.md)):
loads cost 2, calls/taken branches pay a refill, divides and single-precision
divide/sqrt cost up to 14, multi-register transfers scale with the register
list, and non-sequential flash fetches pay the programmed FLASH_ACR LATENCY
unless the ART prefetch/cache hits. A board converts total cycles to
nanoseconds from the RCC clock, advances SysTick/DWT, and runs due events.
Same-time callbacks execute in insertion order and have a bounded callback
count.

`World` gives every board an independent virtual CPU timeline. In the exact
scheduler (`--cross-board-window-ns 0`), boards ready at the same timestamp
start in configuration order and the event loop advances to the earliest
instruction completion or callback. The instruction quantum bounds same-time
work; it does not serialize board time.

The default network scheduler allows bounded skew: boards run ahead locally
to a rendezvous, where shared effects are synchronized. Shared callbacks retain
their logical timestamps, but remote boards can observe their effects later
than in exact mode. Use exact mode as the reference when comparing
instruction-level timing across boards. Both modes share the same event loop,
trace recorder, and virtual CAN buses.

### Event ownership and worker slices

Every callback belongs to one board lane or to the shared domain. Ownership is
inherited by nested scheduling. Per-owner queues and clocks provide local horizons
without changing the global timestamp/sequence order.

This ownership supports conservative independent execution: board-local callbacks
invalidate only their lane's lookahead, while shared callbacks and shared MMIO
synchronize lanes in deterministic order.

During a bounded window, each lane advances its own board and drains its local
events. At the rendezvous, the coordinator merges buffered traces and applies
staged CAN commands in timestamp, board, and sender sequence order. Trace
observers run on the coordinator.

### Execution paths

The bounded-window scheduler calls `Board::runOwnerSlice`. Where supported,
`NativeJit` retires work within credit bounded by the window deadline,
board-local events, and SysTick. The board accounts for the retired prefix
before processing instruction-boundary work or taking a checked step.

The exact scheduler can also use native code for eligible single-board and
pure-idle work. Instruction tracing and spin detection select checked steps.
See [Performance](performance.md) for the execution paths and their limits.

## Traces

Every trace record has a simulated timestamp and monotonic insertion sequence.
Peripheral sources use `board.device`; virtual CAN sources use `bus/node`.
Instruction tracing is optional because it is much larger than lifecycle and device
tracing. See the [JSONL trace contract](tracing.md).

## Fidelity boundary

The emulator is instruction-level with documented pipeline-per-class and
flash wait-state timing, not bus-cycle-accurate. AHB/APB prescalers, I-cache
line hits (the ART model is prefetch-only and conservative on branch misses),
CAN arbitration timing, analog/electrical behavior, debug transport, and many
register corners are simplified. Simulated time is suitable for deterministic
regression tests, not hardware performance prediction.

Required tests use synthetic firmware and direct fixtures. External firmware is an acceptance input, never a source of
application-specific behavior. The optional
[hardware comparison](hardware_comparison.md) validates deterministic architectural
state through OpenOCD without treating physical timing as an emulator contract. See
[Testing](testing.md) for the validation matrix.

## Type conventions

Every integer is a fixed-width `<cstdint>` type, always `std::`-qualified. Bare
`int`, `unsigned`, `long`, `short`, and `long long` do not appear in declarations,
parameters, or members. Include `<cstdint>` in any file that names one: libc++
leaks it through other headers while libstdc++ does not, so relying on the leak
builds on macOS and fails on Linux.

Widths follow the emulated hardware. A Cortex-M4 register or peripheral index is
`std::uint32_t`, an exception number `std::uint16_t`, a cycle budget
`std::uint64_t`. Widening one of these to quiet a warning desynchronizes the model
from the guest, so narrow deliberately and visibly with an explicit `static_cast`.

Left alone: `char` (the character type behind `std::string` and paths), `int main()`,
ordinary words like "unsigned integer" in comments and error strings, and the
floating types. `float` and `double` are binary32 and binary64 on every supported
target, but `long double` is x87 80-bit on x86-64 Linux and plain binary64 on
AArch64 macOS; the timer and watchdog tick arithmetic relies on that wider
significand, and no `<cstdint>` or C++23 `<stdfloat>` type can name it.
