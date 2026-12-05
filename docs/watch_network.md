# Live network monitoring

`fil watch` runs a configured multi-board CAN network in short simulated-time
slices, prints selected trace events as they occur, and accepts CAN frames on
standard input. It is intended for interactive diagnostics and host-driven testing;
use [`run`](options.md#run-a-board-or-network) with `--trace` when a persistent,
byte-reproducible JSONL artifact is required. For interprocess control with
binary traces over stdio or TCP, use [`serve`](serve_network.md).

To decode bus frames, pass `--dbc BUS=FILE` once per bus. For example:

```bash
./build/fil watch configs/boards/sensor_node.json --duration 1s \
  --dbc sensors=examples/sensor_node/sensor_node.dbc
```

Matching CAN trace lines retain their raw fields and append the message name
and signal values. Use `--live-filter can_tx --live-filter can_rx` to see both
directions. Unmatched or truncated frames still appear as raw trace lines.
The [console](gui.md#configure-can-decoding) uses the same decoder.

## Start a monitor

`watch` paces simulation time to wall-clock time: after each slice it
waits until wall time catches up before running the next one, so live
consumers observe real message rates. When the model runs slower than real
time there is nothing to wait for and slices run back-to-back; trace order is
unchanged either way. Pass `--no-wall-pacing` to always run back-to-back.

```bash
./build/fil watch configs/networks/sensor_network.json \
  --refresh-ms 10 \
  --live-filter can_tx \
  --live-filter can_rx \
  --control-stdin
```

The command first prints the network name, then prints each selected event in a
human-readable form:

```text
watching network sensor_network
[5.000 ms] sensors/external can_tx id=0x123 extended=false fd=false brs=false dlc=4 length=4 data=01020304
```

Live output is not JSONL. Fields depend on the event type; see the
[JSONL trace contract](tracing.md) for event names, source shapes, and field
meanings.

By default, only `can_tx` events are printed. The first `--live-filter TYPE` replaces
that default, and the option may be repeated to select multiple exact event types.
For example, `--live-filter can_tx --live-filter can_rx` displays both directions.

## Inject CAN frames

While the monitor is running, enter one command per line:

```text
sensors:0x123:01020304
sensors:0x456:aabb
```

The syntax is `BUS:ID:HEXDATA`. The bus must be declared in the network
configuration. Standard 11-bit and extended 29-bit identifiers are accepted;
identifiers above `0x7ff` are treated as extended. Payloads must contain an even
number of hexadecimal digits and use a valid classic CAN or CAN-FD length. Frames
are injected at the network's current simulated time.

## Inject ADC and GPIO values

ADC and GPIO commands take effect immediately at the current simulated time:

```text
adc sensor_node ADC1 1 2048
gpio sensor_node GPIOA 1 1
gpio sensor_node GPIOA 1 release
```

The `adc` command sets the constant input value for one ADC channel; the board
and instance must name a configured board and its ADC peripheral, the channel
must be 0..19, and the value must be 0..4095. The `gpio` command drives one
externally controlled input pin; the port must name a GPIO peripheral such as
`GPIOA`, the pin must be 0..15, and the value is `0`, `1`, or `release` to stop
driving the pin and let firmware outputs own it.

Enter `quit` or `exit` to stop cleanly. Invalid commands are reported to standard
error and ignored without stopping the simulation.

## Options and stopping behavior

| Option | Meaning |
|---|---|
| `--duration D` | Stop after at most `D` simulated time; bare values are seconds and suffixes `us`, `ms`, `s`, and `m` are accepted. `0` and the default mean unlimited. The monitor also stops if all boards reach terminal CPU boundaries. Without a duration, it runs until `quit`, `exit`, standard-input EOF, or all boards stop. |
| `--refresh-ms N` / `--refresh-us N` | Run and poll input in slices of `N` simulated milliseconds or microseconds; defaults to 100 µs and must be nonzero. |
| `--no-wall-pacing` | Run slices back-to-back instead of pacing simulation time to wall-clock time. Pacing is on by default. |
| `--live-filter TYPE` / `--trace-type TYPE` | Print one exact trace event type. Repeat to select more than one type; default `can_tx`. |
| `--instruction-budget N` | Set the per-board instruction budget used for each run slice; default and `0` are unlimited. |
| `--quantum N` | Set the deterministic network scheduling quantum; defaults to `1024`. |
| `--adc-decimation N` | Keep one of every `N` continuous ADC scans; factor 1–1024, default 1. |
| `--trace-instr` | Emit instruction trace events; add `--live-filter instr` to print them. This diagnostic safely disables eligible RAM capsules. |
| `--detect-spin` | Enable spin-loop detection; off by default. This diagnostic safely disables eligible RAM capsules. |
| `--strict-mmio` | Treat accesses outside modeled MMIO blocks as faults. |
| `--lenient-mmio` | Use lenient MMIO handling; this is the default. |
| `--control-stdin` | Accepted compatibility marker; standard input is always monitored. |

See [CLI options](options.md) for the command reference and defaults. JIT and eligible guarded RAM capsules are
automatic. Capsule guards preserve event and observation ordering; custom
callbacks and unsupported DMA paths remain barriers.
Tracing and spin diagnostics safely disable capsules rather than failing because
of their automatic availability.
`watch` prints selected events as human-readable lines; the companion
[`serve`](serve_network.md) uses a documented binary
protocol instead.

When a finite `--duration` is present, standard-input EOF does not end the run; the
network continues toward the requested simulated-time limit unless all boards
reach terminal CPU boundaries first. Without a duration, EOF stops the monitor.
