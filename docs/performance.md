# Performance

## Native execution

`NativeJit` is the shared compiler for little-endian AArch64 and x86-64 hosts.
It lazily decodes regions of Thumb basic blocks, emits host code, and dispatches
to compiled block entries by guest PC. A cache is reused while its code window,
execution generation, and flash timing inputs match.

The caller grants instruction and cycle budgets. For a board run, cycle credit
ends at the earliest applicable event, SysTick interrupt, or run deadline. The
native result carries the retired counts and the last fetch endpoint so checked
execution can pick up at the next instruction. Accesses that require the
device model (such as MMIO), unsupported instructions, and accesses outside the
direct memory windows return to checked execution.

Both emitters handle scalar loads and stores in direct memory windows. The
SRAM check is inline; flash reads and CCM accesses use a secondary path.
A miss returns with only the completed prefix retired, so the interpreter
performs MMIO and raises memory faults at the original instruction. AArch64
also emits register-list transfers and a wider set of integer operations.
On x86-64, an instruction outside the emitter's supported set ends the native
block at that instruction, leaving any preceding instructions eligible.

Instruction tracing, spin detection, breakpoints, watchpoints, and detailed
data-bus timing require checked execution where those options apply. Library
callers can set `BoardRunOptions::enable_jit` or `WorldRunOptions::enable_jit`
to `false` for a reference run. `fil run --jit-stats` prints the opt-in
diagnostic counters.

## PC profiling and CPU state

`--profile` enables a deterministic weighted PC profile. Each native span or
checked step attributes its retired instruction count to the PC at the
execution boundary; `--profile-top N` controls how many hotspot rows appear in
the run report (default 8). ELF-backed Cortex-M boards resolve symbols and
offsets; AArch64 Linux runs print raw PCs. TUI and GUI samples use the same
`fil::sim::ProfileSampler` and `ProfileSummary` data.

Native JIT runs are also observable as bounded spans. Each span records entry
and exit PC, last instruction PC, instructions, cycles, exit reason
(`budget`/`fallback`/`uncompiled`/`invalid`), and whether it folded an idle
loop. Board and AArch64 core keep the last 64 spans; `fil run --jit-spans N`
prints the newest N, the TUI and GUI Profiling view show recent spans live, and
`Board::recentJitSpans()` / `CortexA53::recentJitSpans()` expose them to code.

Use `fil inspect-cpu config.json --json` for machine-readable state, or
`fil tui config.json` for a live terminal view of both state and hotspots. The
GUI exposes the same data in its **Profiling** CPU sub-view and copies state in
the shared grouped text format.

## Network scheduling

The default independent scheduler lets each board advance to a rendezvous.
Eligible lanes can run on persistent workers. Owner-local events are serviced
within the slice, and the coordinator replays staged CAN operations in timestamp,
board, and sender sequence order. Pure idle loops can be advanced in larger
windows where the scheduler has a known wake horizon.

Use `--cross-board-window-ns 0` to select the exact scheduler for cross-board
timing comparisons. It dispatches by simulated readiness, using native
execution only for eligible single-board or pure-idle work. To compare
serial and parallel implementations of the same independent schedule, keep the
window fixed and use `--no-parallel-lanes` for the serial run.

Keep `--adc-decimation 1` to model every continuous ADC scan. Changing the
decimation or window changes the workload's modeled behavior; hold both fixed
when comparing builds. See [CLI options](options.md) for defaults.

## Build

```bash
make BUILD_DIR=build-release BUILD_TYPE=Release IPO=ON test
```

`make release` enables IPO where supported. Makefile builds use host CPU tuning
by default; set `NATIVE=OFF` for portable builds. Direct CMake builds are
portable unless `-DFIL_ENABLE_NATIVE=ON` is set.

### Profile-guided optimization

```bash
make pgo
```

This builds an instrumented binary, runs the training workload and tests,
merges the profiles, then builds and tests the optimized binary. Override the
workload with `PGO_TRAIN_ARGS` and use matching `PGO_CXX` and `LLVM_PROFDATA`
versions. Retrain after material changes to code, firmware, or the toolchain.
The individual stages are `pgo-generate`, `pgo-train`, `pgo-merge`, `pgo-use`,
and `pgo-test`.

## Validation

Use the same firmware, inputs, scheduler settings, and stopping conditions in
both runs. Compare guest instruction and cycle counts, final CPU and RAM state,
and event traces. For native execution changes, run the `NativeJit`, `Board`,
and `WorldTime` CTest cases. See the [testing guide](testing.md) for the
required suite and the [benchmark CI guide](benchmark-ci.md) for profiling
workloads.
