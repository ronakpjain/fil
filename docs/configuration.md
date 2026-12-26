# Configuration

Configuration files are strict JSON with `schema_version: 1`. Duplicate keys, unknown keys, invalid types, and out-of-range values are rejected. A referenced path is resolved relative to the configuration file containing it, not the process working directory.

Unsigned values may be JSON integers or strings. String values accept decimal, hexadecimal with `0x`, and binary size suffixes `K` and `M`.

## MCU configuration

An MCU file defines memory geometry:

```json
{
  "schema_version": 1,
  "name": "stm32g474retx",
  "flash_base": "0x08000000",
  "flash_size": "512K",
  "sram_base": "0x20000000",
  "sram_size": "128K",
  "ccm_sram_base": "0x10000000",
  "ccm_sram_size": "32K",
  "hse_hz": 16000000,
  "cpu": "cortex-m4"
}
```

All memory fields shown above are required. `hse_hz` is optional and defaults to
8 MHz; set it to the board's external high-speed oscillator frequency so HSE and
HSE-derived PLL timing match the firmware's clock assumptions.

`cpu` is optional and selects the Cortex-M core model: `cortex-m4` (default),
`cortex-m7`, or `cortex-m33`. Cortex-A profiles are rejected in the legacy `cpu`
field.

For multi-core MCUs and heterogeneous SoCs, replace `cpu` with a `cpus` array of
named cores. Each profile may be Cortex-M (`cortex-m4`, `cortex-m7`,
`cortex-m33`) or Cortex-A (`cortex-a35`, `cortex-a53`, `cortex-a55`,
`cortex-a57`, `cortex-a72`, `cortex-a76`). Names must be unique, and `cpu` and
`cpus` are mutually exclusive. A homogeneous MCU is simply a `cpus` list with
one M-profile entry.

```json
{
  "schema_version": 1,
  "name": "nxp_imx93",
  "flash_base": "0x00000000",
  "flash_size": 0,
  "sram_base": "0x40000000",
  "sram_size": "512M",
  "ccm_sram_base": "0x00000000",
  "ccm_sram_size": 0,
  "hse_hz": 24000000,
  "cpus": [
    {"name": "a55_0", "profile": "cortex-a55"},
    {"name": "a55_1", "profile": "cortex-a55"},
    {"name": "m33", "profile": "cortex-m33"}
  ]
}
```

The committed `configs/mcus/nxp_imx93.json` describes a heterogeneous
2× Cortex-A55 + Cortex-M33 topology over shared RAM. `fil run` on an STM32G4
board config still requires exactly one Cortex-M core; the
`fil::soc::HeterogeneousMachine` runtime schedules any configured mix of
Cortex-A and Cortex-M cores over one shared memory span.

## Board configuration

A board binds one MCU, one firmware ELF, run defaults, and deterministic external devices:

```json
{
  "schema_version": 1,
  "name": "example_board",
  "mcu": "../mcus/stm32g474retx.json",
  "elf": "../../firmware/example.elf",
  "vector_base": "0x08000000",
  "run": {
    "default_duration_ms": 1000,
    "max_instructions": 50000000
  },
  "gpio": {
    "PA0": {"mode": "input", "value": true, "trace": false}
  },
  "can": {
    "FDCAN1": {"bus": "vcan", "loopback": false}
  },
  "usart": {
    "USART1": {"rx": [72, 105], "tx_log": "logs/usart1.bin"}
  },
  "adc": {
    "ADC1": {
      "channels": {
        "2": 2048,
        "3": {"type": "constant", "value": 1024},
        "4": {"type": "sine", "min": 100, "max": 3900, "period_ms": 1000}
      }
    }
  },
  "spi": {
    "SPI1": {"device": "echo"}
  }
}
```

`vector_base` and every peripheral section are optional. Run defaults are 1000 simulated milliseconds and 50,000,000 instructions when `run` is omitted.

Supported board names and values are:

- GPIO pins `PA0` through `PG15`; `mode` is `input`, `output`, `alternate`, or `analog`.
- `FDCAN1`, `FDCAN2`, and `FDCAN3`; the named bus must exist in a network config.
- `USART1`, `USART2`, and `USART3`; `rx` is a deterministic byte array.
- `ADC1` through `ADC4`; scalar and `constant` values are 0 through 4095, and sine periods must be nonzero.
- `SPI1`, `SPI2`, and `SPI3`; built-in devices are `zero` and `echo`.

Current binding details matter when authoring tests:

- GPIO `value` installs an external input override. `mode` and `trace` are validated metadata; firmware MMIO still controls MODER, and modeled output transitions are available in the normal trace.
- `tx_log` is resolved relative to the board file, opened in binary truncate mode at
  board initialization, and receives transmitted bytes immediately. `--trace` also
  captures timestamped USART transmit records. The log's parent directory must
  already exist.
- Network-config `run` attaches configured FDCAN instances to virtual CAN buses. A board-config `run` validates the FDCAN instance but has no virtual bus attachment.
- The ADC register model currently converts external channels 0 through 19. A
  conversion completes after a deterministic 5 us default delay and samples the
  configured source at that simulated timestamp. Constants return their configured
  12-bit value; sine sources repeat over `period_ms` between `min` and `max`, rounded
  to the nearest integer. Unconfigured channels return zero. The schema accepts
  channel names through 31 for forward compatibility.
- SPI `zero` returns zero-filled response bytes; `echo` returns transmitted bytes immediately.

## Network configuration

A network declares CAN buses by string ID and a stable board order:

```json
{
  "schema_version": 1,
  "name": "sensor_network",
  "buses": {
    "sensors": {"type": "can", "bitrate": 500000}
  },
  "boards": [
    "../boards/sensor_node.json",
    "../boards/sensor_node_peer.json"
  ]
}
```

Bus IDs are string keys in network configs and string values in board attachments and CAN stimuli/expectations. At least one board is required. Only `type: "can"` is supported, bitrate must be nonzero, board names must be unique, and every board CAN attachment must name a declared bus. Board array order is the deterministic round-robin scheduling order. CAN buses default to `timing: "timed"`, arbitrating classic CAN sender-head requests on the world's shared event loop using the configured bitrate; e.g. `{"type":"can","bitrate":500000,"queue_capacity":256}`. `timing` accepts `timed` (`timed_fifo` remains a deprecated input alias) or the explicit `immediate` mode; `queue_capacity` bounds queued plus in-flight requests and defaults to 256. Equal arbitration keys use stable admission order; same-ID physical error/retransmission behavior and CAN-FD timed submissions are not modeled. Set `timing: "immediate"` for synchronous delivery when needed.

`configs/networks/sensor_network.json` connects two instances of the
[bundled sensor firmware](../examples/sensor_node/README.md) to the `sensors`
bus. Both nodes use the same ELF but have independent input sources and device
state.

## Stimulus scripts

A network's optional `stimuli` array contains paths to versioned JSON stimulus scripts. Paths are resolved relative to the network file. `run` and `watch` validate each script's targets and schedule its events relative to simulation time zero before emulation begins. Independent script files can be composed in one network, and event order is deterministic for events with equal timestamps.

```json
{
  "schema_version": 1,
  "name": "startup",
  "events": [
    {"type":"gpio", "at_ms":0, "board":"sensor_node", "pin":"PA1", "value":true},
    {"type":"adc", "at_ms":0, "board":"sensor_node", "instance":"ADC1", "channel":1, "value":650},
    {"type":"can", "at_ms":500, "repeat":{"every_ms":500,"count":5}, "bus":"sensors", "id":"0x231", "data":[0,41,0,0]},
    {"type":"usart", "at_ms":100, "board":"sensor_node", "instance":"USART1", "bytes":[72,105]}
  ]
}
```

Each event requires `at_ms` and a `type`:

- `can`: requires `bus`, `id`, and a `data` byte array. `extended`, `fd`, and `brs` are optional; an ID above `0x7ff` defaults to extended format. CAN-FD payload sizes follow the legal DLC lengths.
- `gpio`: requires a board instance name, `pin` (`PA0` through `PG15`), and `value` (`true`, `false`, or `"release"` to remove an external override).
- `adc`: requires a board, ADC `instance`, channel 0–19, and sample `value` 0–4095.
- `usart_rx` (also accepted as `usart`): requires a board, USART `instance`, and a byte array to append to its receive queue.

Any event may include `repeat: {"every_ms": interval, "count": total}`; count includes the initial event. Repeats are finite and use millisecond intervals. An optional root `expect` array defines output requirements; each entry has `at_ms` and `window_ms` and passes only if firmware produces a matching output during the inclusive interval `[at_ms, at_ms + window_ms]` (relative to simulation time zero). External/injected inputs are never considered output; a match already observed within the window passes, a missing match fails at `window_end_ns + 1`, and unresolved checks are incomplete when execution stops early. All target names are checked against the loaded network before any event from that script is queued.

Two expectation kinds are supported:

- `type: "can"` with `bus`, `id`, exact `data` bytes, and optional `extended` requires a firmware-originated transmit on that exact bus (bus identity is exact and injected frames cannot satisfy it).
- `type: "gpio"` with `board`, canonical `pin` (for example `PB14`), and boolean `value` requires firmware to drive that output pin to the level during the window (a `gpio_output` transition).

```json
"expect": [
  {"type":"can", "bus":"sensors", "id":"0x321", "data":[1,2], "at_ms":20, "window_ms":10},
  {"type":"gpio", "board":"sensor_node", "pin":"PA5", "value":true, "at_ms":20, "window_ms":10}
]
```

Expectation input records (`can_tx`, `gpio_output`) are internally recorded while checks are active, even if `--trace` was not requested; no trace artifact is written unless requested. Because they are recorded through the per-lane capture path, an expectation-only `run` keeps the parallel lane scheduler.

`run` prints each expectation in a dedicated block after the run summary, failures first, using `[FAIL]`/`[INCOMPLETE]`/`[pass]` markers, and exits nonzero for unmet checks. When a stimulus script contains expectations, both `run` and `watch` emit lifecycle trace records: `expectation_pending`, then exactly one of `expectation_pass`, `expectation_fail`, or `expectation_incomplete`. Each record includes stable, unique `check_id` (`stimulus/<stimulus_index>/<script>/expect/<expect_index>`), where `stimulus_index` is the zero-based position in the network config's `stimuli` array; this distinguishes repeated attachments and different scripts with the same name. Records also include script/index, the expected target and inclusive window timestamps, and for passes the matched record fields and time. A match is emitted as soon as the relevant record is observed.

Select lifecycle events in the live watch trace with, for example, `--trace-type expectation_pending --trace-type expectation_pass --trace-type expectation_fail --trace-type expectation_incomplete` (`--live-filter` remains an alias). Expectation input records are retained internally while checks are active even if they are not selected for display. Trace JSONL serialization carries these same event records. `inspect-config` accepts stimulus-script files directly.

## Inspection and execution

Validate and print a normalized summary without starting emulation:

```bash
./build/fil inspect-config configs/mcus/stm32g474retx.json
./build/fil inspect-config configs/boards/sensor_node.json
./build/fil inspect-config configs/networks/sensor_network.json
./build/fil inspect-elf path/to/firmware.elf
./build/fil disasm-window path/to/firmware.elf --addr 0x08001234 --count 32
```

CLI options override run defaults without modifying JSON:

```bash
./build/fil run configs/boards/sensor_node.json \
  --duration 1s \
  --instruction-budget 50000000 \
  --strict-mmio

./build/fil run configs/networks/sensor_network.json \
  --duration 100ms \
  --instruction-budget 5000000 \
  --quantum 1024 \
  --inject-can sensors@5:0x123:0102 \
  --inject-can sensors@20:0x456:aabb
```

For a network, `--duration` is a shared simulated-time deadline and
`--instruction-budget` is an independent budget for each board. The repeatable
`--inject-can BUS[@TIME_MS]:ID:HEXDATA` option schedules validated classic CAN or
CAN-FD frames on a declared bus; omitting `@TIME_MS` means time zero.
