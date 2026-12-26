# CLI options

Run `fil --help` for a synopsis. For JSON inputs, see
[Configuration](configuration.md); for building, see the [README](../README.md)
and `make help`.

## Defaults

JIT is automatic. `run`, `watch`, and `serve` have unlimited simulated time and
instruction budgets by default. Only `run` on a board config uses the board's
nonzero `run.default_duration_ms` and `run.max_instructions` as defaults. `watch`
and `serve` use their network defaults even when given a single board config.
`debug` sessions are unlimited and also ignore those configured run defaults.
Network commands use independent board slices with a **100,000 ns (100 µs)
cross-board synchronization window** by default.
This is a bounded-skew communication model, not exact cross-board instruction
ordering. ADC, timers, DMA and interrupts still execute locally at full fidelity.
Instruction tracing, spin detection and the alternative loop scheduler retain
exact scheduling fallbacks.

**ADC decimation defaults to 1 (full fidelity).** `--adc-decimation N` accepts
1–1024; values above 1 trade fidelity for speed by skipping continuous ADC scans
and their sample, DMA, and interrupt effects.

For VS Code, see [cortex-debug integration](vscode.md): `fil debug` works as an
external GDB server (`"servertype": "external"`).

## CPU state and live TUI

`fil inspect-cpu <config.json>` loads a board or network without executing it and
prints a grouped, human-readable CPU state snapshot from the shared
`fil::cpu::CpuStateSnapshot` API. Options: `--board NAME`, `--core NAME`,
`--register NAME` (single value output), and `--json` (stable object with a
`boards` array). The same snapshot formatter is used by `--cpu-state`, the debug
telnet monitor's `state` command, the TUI, and the GUI clipboard export.

```bash
fil inspect-cpu board.json
fil inspect-cpu board.json --register pc --json
```

`fil tui <config.json>` runs a live terminal dashboard for one board
(`--board NAME`, default first): colored CPU-state cards, MIPS gauge, execution
mix bar, JIT counters, weighted hotspot bars, JIT-span timelines, and a MIPS
sparkline. `--frames N` renders a bounded number of frames; `--refresh-ms N`
sets the step/refresh interval; `--width N` fixes the panel width (80–180);
`--color` forces ANSI colors and `--no-color` disables them (colors are automatic
on a TTY and respect `NO_COLOR`). Interactive keys: `q` quits, space pauses.
`fil run --profile` prints the hotspot profile in the run report for boards,
networks, and AArch64 Linux runs.

## Output and exit status

`inspect-*`, `disasm-window`, `run`, and `watch` write results to stdout and
report command errors on stderr. `serve` reserves stdout for protocol frames.
Exit codes are `0` for success, `2` for an invalid command or option, `3` for a
configuration failure, and `4` for input-loading or execution failures; `70` is
reserved for internal errors. A nonzero exit may still have a run report or
partial trace, so scripts should check the exit code before using the results.

## Run a board or network

| Command | Input / behavior |
| --- | --- |
| `fil run <config.json>` | Detects a board or network config and runs it to completion by default. |
| `fil watch <config.json>` | Live monitor for a network config; a board config is accepted as a one-board network. |
| `fil serve <config.json>` | Binary stdio or TCP service; a board config is accepted as a one-board network. |

Run prints an indented human-readable report: the first line names the board or
network, summary fields are aligned underneath it, and each network board appears
on its own `board:` line with its stop reason, instruction count, final PC, and
clock. Simulated time is shown with a unit and the exact
nanosecond count. Stimulus expectations print as a dedicated block after the
summary, with failures first; `--jit-stats` adds opt-in internal JIT counters.
The report uses colors only when stdout is an interactive terminal; a non-empty
`NO_COLOR` environment variable disables them.

```bash
fil run board.json --duration 1s
fil run network.json --duration 1s --strict-mmio
```

| Option | Purpose / default |
| --- | --- |
| `--duration D` | Unlimited unless a board config sets nonzero `run.default_duration_ms`; network default is unlimited. Bare values are seconds; `us`, `ms`, `s`, and `m` suffixes are supported. `0` means unlimited. |
| `--instruction-budget N` | Unlimited unless a board config sets nonzero `run.max_instructions`; network default is unlimited, per board. `0` means unlimited. |
| `--strict-mmio` / `--lenient-mmio` | Fault on unmodeled MMIO or allow compatibility behavior; default lenient. |
| `--trace FILE` | Write JSONL events; off by default. |
| `--trace-instr` | Include instruction events; off by default. |
| `--detect-spin` | Stop on proven repeated CPU state; off by default. Can stop legitimate idle loops. `--no-detect-spin` restores the default. |
| `--allow-breakpoint` | Accept a firmware breakpoint as a successful stop; off by default. |
| `--adc-decimation N` | Explicit fidelity-for-speed tradeoff; default 1. |
| `--jit-stats` | Print internal JIT counter groups (debug only) in the run report; off by default. |
| `--cpu-state` | Print the final grouped CPU register snapshot after the report; off by default. |
| `--profile` | Print weighted PC hotspots (instructions attributed per boundary PC); off by default. |
| `--profile-top N` | Number of hotspot rows to print (1–128); implies `--profile`, default 8. |
| `--jit-spans N` | Print the N most recent native JIT spans (1–64): entry/exit PC, instructions, cycles, exit reason, idle-fold flag. |

Board-only stop controls: `--stop-address ADDR` or `--stop-at-symbol NAME`.
If both are supplied, the symbol takes precedence.

Network-only controls:

- `--quantum N`: exact-scheduler work cap; default 1024, must be nonzero.
- `--parallel-lanes` / `--no-parallel-lanes`: use eligible parallel owner lanes
  by default; disable them for serial validation. Tracing and observation barriers
  can require serial fallback.
- `--cross-board-window-ns N`: independent execution window, default 100000
  (100 µs).
  Shared callbacks run at rendezvous with their logical timestamps preserved;
  a receiving board observes the effect at its next instruction boundary.
  Communication delay is bounded by one window plus ordinary in-flight
  instruction latency. Larger values increase allowed cross-board skew.
  `0` selects the exact reference scheduler.
- `--inject-can BUS[@TIME_MS]:ID:HEXDATA`: repeatable CAN injection; omitted
  time means time zero.

See [Tracing](tracing.md) and [Performance](performance.md) for details.

## Live monitoring and binary service

```bash
fil watch network.json
fil serve network.json
```

Both accept `--duration`, `--instruction-budget`, `--quantum`, MMIO controls,
`--trace-instr`, `--detect-spin`, `--cross-board-window-ns`,
`--parallel-lanes`, `--no-parallel-lanes`, and `--adc-decimation` from above.
Duration and instruction budget default to unlimited; `0` also means unlimited.
For watch and serve, the instruction budget applies per board per run slice.
Neither accepts `--trace FILE`. `serve --transport tcp` waits for one client
before starting the simulation. TCP options are `--bind ADDR` (default
`127.0.0.1`) and `--port N` (default `5555`; `0` selects an ephemeral port).
The default transport is `stdio`.

| Option | Purpose / default |
| --- | --- |
| `--refresh-ms N` / `--refresh-us N` | Simulated time per slice in milliseconds or microseconds; default 100 µs, must be nonzero. |
| `--live-filter TYPE` / `--trace-type TYPE` | Repeatable event filter; default `can_tx`. The first explicit filter replaces the default. |
| `--dbc BUS=FILE` | Watch only. Load one DBC per named CAN bus and append decoded signals to matching trace lines. |
| `--no-wall-pacing` | Run slices back-to-back instead of pacing to real time; live I/O stays active. |

Watch stdin accepts CAN frames, ADC/GPIO changes, and `quit`/`exit`.
Control is always active; `--control-stdin` is an optional watch-only
compatibility marker. Unlimited runs stop on clean EOF; finite runs do not.
See [Live monitoring](watch_network.md) for text commands and
[Binary network service](serve_network.md) for the protocol.

## GDB remote debugging

```bash
fil debug board.json --gdb-port 3333
arm-none-eabi-gdb path/to/firmware.elf
(gdb) target remote 127.0.0.1:3333
```

`debug` loads a board config, or a network config with `--board NAME`, and
serves the selected board through the GDB Remote Serial Protocol on a TCP endpoint. Connect any RSP-speaking GDB; GDB loads symbols, source, and
line information from the firmware ELF itself. A second endpoint serves an
OpenOCD-style telnet monitor that can inspect memory and registers while the
target keeps running. The server keeps accepting GDB connections as long as
the process runs; `--once` exits after the first session ends (detach, kill,
or disconnect).

Execution is unlimited while debugging: configured board-run duration and
instruction defaults do not apply, and the firmware runs until a breakpoint,
trap, fault, or interrupt (Ctrl+C). The server exposes the Cortex-M4 core
registers, FPv4-SP FPU registers (`s0`–`s31` via `d0`–`d15`), system registers
(`msp`, `psp`, `control`, `primask`, `basepri`, `faultmask`), and the complete
target memory map.

| Option | Purpose / default |
| --- | --- |
| `--board NAME` | Select the board to debug within a network (required for network configs). |
| `--cross-board-window-ns N` | Cross-board observation window while debugging a network; default 100000 (the scheduler default). `0` selects the exact serial debug scheduler. |
| `--gdb-port N` | GDB TCP port; default 3333. `0` selects an ephemeral port and prints it. |
| `--gdb-address ADDR` | Local listen address for both endpoints; default `127.0.0.1`. |
| `--telnet-port N` | Telnet monitor port; default 4444. `0` selects an ephemeral port. |
| `--no-telnet` | Disable the telnet monitor endpoint. |
| `--once` | Exit after the first GDB session instead of waiting for another. |
| `--strict-mmio` / `--lenient-mmio` | Fault on unmodeled MMIO or allow compatibility behavior; default lenient. |

Behavior and boundaries:

- Software (`Z0`) and hardware (`Z1`) breakpoints are emulator-side host
  breakpoints, so firmware memory is never patched. While any breakpoint is
  set, execution uses exact single-instruction stepping so a prepared block can
  never run past a requested address.
- Debugger memory reads and writes are real bus accesses: reading an MMIO
  register applies that device's modeled read side effects (for example
  read-to-clear flags), and writing flash or RAM invalidates prepared code.
- Data watchpoints (`watch`, `rwatch`, `awatch`) are evaluated exactly at
  instruction boundaries: the run stops after the instruction whose load or
  store matched. There is no hardware watchpoint-count limit.
- GDB receives a memory map for flash/RAM/CCM regions, so `load` programs flash
  through `vFlashErase`/`vFlashWrite`/`vFlashDone` instead of raw writes. With
  a flash region mapped, GDB refuses direct `set {…}` writes to flash; use
  `monitor mww`/`mwh`/`mwb` to patch flash during a debug session.
- Semihosting is opt-in: `monitor arm semihosting enable` services `BKPT 0xAB`
  and prints `SYS_WRITE0`/`SYS_WRITE` output to the GDB console while execution
  continues.
- The GDB port also accepts concurrent **read-only live sessions**, used by
  cortex-debug's Live Watch. They are serviced between execution slices and
  never halt the target; while it runs they may read RAM/ROM/flash and register
  snapshots, and every write, resume, breakpoint, or monitor request is
  refused.
- `monitor reset` and the `R` packet restore reset state. With
  `target extended-remote`, `vRun` starts a fresh inferior from reset state, so
  `(gdb) run` restarts the selected firmware. `D` and `k` end the session.
- Network debugging selects one CPU; it does **not** pause the world. Other
  CPUs keep their normal parallel lanes and the bounded cross-board window,
  and peripheral events and CAN delivery continue while the selected CPU is
  stopped, before GDB connects, and between sessions. Step executes one
  selected-CPU instruction; continue resumes at current world time, without CPU
  catch-up. Reset commands reset only the selected board. Network stimuli are
  scheduled normally. Use the selected board's ELF for GDB symbols.
- Stops are exact for the selected CPU. A non-empty stop set (breakpoint,
  watchpoint, or step) makes that board's owner slice single-step, so a
  prepared block can never run past a requested address. While a stop set is
  active that board's exact stepping, not its peers, bounds session speed. With
  no active stop set the selected CPU uses the same bounded owner slices as a
  normal run, so a free-running `continue` runs near production speed.
- A debugger stop is reported at the next window boundary, after every lane
  parks, so peers can be at most one window ahead — the same bounded-skew
  observation the default network scheduler already provides. Pass
   `--cross-board-window-ns 0` for the exact serial scheduler, the reference
   for comparing cross-board timing in traces.
- There is no modeled hardware debug-freeze policy: scheduled peripherals
  continue and pending CPU-boundary work settles when execution resumes. This
  is not an emulation of STM32 DBGMCU freeze registers.
- VS Code users can drive the server through the cortex-debug extension; see
  [cortex-debug integration](vscode.md).
- The hardware debug transport (DHCSR, DWT, hardware breakpoint units) is not
  modeled; stops, stepping, and breakpoints are host-side operations on the
  deterministic emulator.

## Telnet monitor

The monitor endpoint is served for the whole `fil debug` lifetime, including
before GDB connects, and it never halts or otherwise perturbs the target. It
is line-based and works with `nc` or any telnet client:

```bash
nc 127.0.0.1 4444
fil monitor
> info
> mdw 0x20000000 4
> regs
> reg r0
> quit
```

| Command | Purpose |
| --- | --- |
| `help` | List commands. |
| `info` | Board name, run state, PC, simulated time, and clock. |
| `regs` | Dump core and system registers. |
| `reg NAME` | Read one register (`r0`–`r15`, `sp`, `lr`, `pc`, `xpsr`, `msp`, `psp`, `control`, `primask`, `basepri`, `faultmask`, `fpscr`, `s0`–`s31`, `d0`–`d15`). |
| `mdw ADDR [COUNT]` | Read 32-bit words (default 16, max 1024). |
| `mdh ADDR [COUNT]` | Read 16-bit halfwords. |
| `mdb ADDR [COUNT]` | Read bytes. |
| `mww/mwh/mwb ADDR VALUE` | Write a 32/16/8-bit value; refused while the target runs. |
| `gdb_sync` | OpenOCD compatibility no-op. |
| `reset [halt\|init]` | Reset the board; refused while the target is running. |
| `quit` / `exit` | Close the connection. |

Detaching leaves the board exactly as it is; a later debugger attaches to the
same state, and its breakpoints start empty. Commands are serviced at
instruction boundaries, so a running `continue`
answers within about one execution slice (1 ms of simulated time). While the
target runs, only RAM/ROM/flash reads are allowed: those have no
firmware-visible side effects, so live inspection stays deterministic. MMIO
reads and `reset` are refused with `error: target is running` until the target
stops. While stopped, MMIO reads are permitted and behave like any other bus
access (including read-to-clear side effects). Several monitor clients may be
connected at once.

## Inspect inputs

- `inspect-config PATH`: validate and normalize MCU, board, network, or stimulus JSON.
- `inspect-elf ELF`: inspect an ELF32 ARM image.
- `disasm-window ELF [--addr ADDR] [--count N]`: decode Thumb instructions;
  defaults to the entry point with the Thumb bit cleared and 32 instructions.
- `--help` / `-h` and `--version`: show usage or version.

## Compare with hardware

`fil compare-stlink board.json` **controls and resets a physical target**, even
without flashing. Read [Hardware comparison](hardware_comparison.md) first.

| Option | Purpose / default |
| --- | --- |
| `--flash` | Explicit permission to flash; off by default. |
| `--memory ADDR:LENGTH` | Repeatable memory range; none by default. |
| `--register NAME` / `--ignore-register NAME` | Repeatable register selection/exclusion; all known registers selected by default. |
| `--stop-address ADDR` / `--stop-at-symbol NAME` | Optional, mutually exclusive stop controls. |
| `--max-instructions N` | Unlimited unless the board config sets nonzero `run.max_instructions`; `0` means unlimited. |
| `--strict-mmio` / `--lenient-mmio` | Default lenient. |
| `--serial ID` | Select a probe; no explicit selection by default. |
| `--openocd PATH` | Default `openocd`. |
| `--timeout-ms N` | Default 10,000. |
| `--artifacts DIRECTORY` | Save comparison artifacts; unset by default. |
