# CPU & Peripheral Console

`fil-gui` is an optional raylib desktop simulator and live CPU/peripheral
visualizer that runs `fil::sim::World` directly in-process.
It uses the Catppuccin Mocha palette (`#1e1e2e` base), Source Sans 3 for controls
and Hack Nerd Font for data.

## Build and run

Install raylib 5.5 or newer with its CMake package, then build both binaries:

```bash
cmake -S . -B build -DFIL_BUILD_GUI=ON
cmake --build build --target fil fil-gui
```

If raylib is installed in a custom prefix, pass `-DCMAKE_PREFIX_PATH=/path/to/prefix`.
The default build does not need raylib.

Run directly on any network or board configuration (defaulting to
`configs/networks/sensor_network.json`):

```bash
./build/fil-gui
./build/fil-gui configs/boards/sensor_node.json
./build/fil-gui configs/networks/sensor_network.json --speed 0.5 --paused
```

`fil serve` remains available for headless stdio/TCP protocol clients; `fil-gui`
loads and steps the simulation in-process for zero-latency multi-CPU inspection,
disassembly, and single-instruction stepping.

## Controls

Use **1–6** to switch workspaces, **I** to hide or restore the sidebar,
**Space** to pause or resume, **S** to step one instruction (**Shift+S** for
100 instructions), **R** to reset the simulation, **/** to focus search on
Trace, CAN, or Inspect, and **H** to toggle Hold/Latest. These shortcuts are
inactive while editing a text field. Mouse-wheel scrolling cycles any hovered
selector picker.

- **CPUs** (1): Live fleet overview and deep internal visualizer for every
  running Cortex-M4 CPU in the network.
  - The left rail provides speed pacing (**0.1×**, **0.5×**, **1×**, **Max**),
    stepping (**Step 1**, **Step 100**, **+1 ms**), **Reset**, aggregate
    real-time/MIPS/lane metrics, and a live card per running CPU with mode
    badge, clock, MIPS, function/PC, JIT/idle/interpreter execution-mix bar,
    and sparkline. Click any CPU card to focus it.
  - **Overview:** Live 4-block Cortex-M4 architecture flow (**Fetch / Decode**,
    **Core ALU & Regs**, **NVIC & SysTick**, **JIT · Stack · FPU**) with
    active signal wires, live Thumb/Thumb-2 disassembly around PC, MIPS/CPI
    throughput sparkline, core registers, and top of stack.
  - **Pipeline & Code:** Full Thumb/Thumb-2 disassembly window (raw opcodes,
    branch target symbols, literal pool values, cycle costs), complete core and
    special registers (`MSP`, `PSP`, `PRIMASK`, `BASEPRI`, `FAULTMASK`,
    `CONTROL`, `xPSR`), and live stack frame with symbolized return addresses
    and `EXC_RETURN` decoding.
  - **Exceptions & FPU:** Active exception nesting chain, SysTick countdown
    progress and time-to-tick, SCB fault diagnostics (`VTOR`, `CFSR`, `HFSR`,
    `SHCSR`, `BFAR`, `DWT.CYCCNT`), 240-IRQ STM32G474 NVIC matrix, and the
    full FPv4-SP-D16 floating-point register bank (`s0..s31`, `FPSCR`, `FPCCR`).
  - Use **Hold** (**H**), **Left**/**Right**, or drag the 128-sample timeline
    scrubber to inspect earlier snapshots across all sub-views.
- **Pause / Resume** (Space) & **Step** (S): Pause every board at a boundary,
  step exact instructions or simulated milliseconds, or **Reset** (R) to restart
  from vector reset state.
- **Inspect** (6): Select a board and choose the CPU or any of 31 peripherals
  from the searchable sidebar tree. Peripheral values come from stored register
  state without triggering read side effects. Use **Up**/**Down** to step
  through registers and hover any bit cell to inspect its bitmask and previous
  state.
  [CPU view](images/cpu-inspector.webp) · [Peripheral view](images/register-inspector.webp)

- **Dashboard** (2): See live GPIO, ADC, and CAN panes alongside the input
  controls. Use **Layout…** to show, hide, or reorder panes and switch between
  grid and stacked layouts. The choices are restored next time you open the
  console.
- **GPIO pane:** Select a port to see its 16 pins. A teal dot means the effective
  pin level is high; a peach ring means it is externally driven. Click a pin
  to select it for the GPIO controls and inspect its mode and latch. Port state
  is sampled about four times a second; use **Trace** for transitions between
  samples.
- **ADC pane:** See the latest raw conversion and a plot of the last three
  simulated seconds for the selected channel. The bar above the plot shows
  the reading relative to the full 0–4095 range. If you haven't chosen a channel,
  the pane follows the first sampled channel on the selected ADC.
- **CAN pane:** Select a bus to see recent TX and RX frames. A matching DBC
  shows the message name and a signal preview, with raw bytes alongside them
  when space permits. Click a row to inspect the raw
  payload and decoded signals in the **CAN** tab, where **Copy** copies both and
  **Reuse** loads the frame into the CAN inject controls.
- **CAN tab:** Search the last 512 frames per bus by ID, message name, or source,
  and narrow to TX or RX. **Hold** freezes the visible log while the simulator
  keeps running. Scrolling into older frames also holds the log; **Resume**
  returns to live traffic. **Copy CSV** copies all matching rows, oldest first,
  with nanosecond timestamps, payloads, and decoded values when available.
- **Signals tab:** Select a frame in **CAN** and click **Plot** beside a decoded
  signal. Up to four signals share a simulated-time cursor and a 1-, 3-, or
  10-second window, each with its own scale and units. The plot backfills recent
  frames, then tracks that bus, source, and direction live. Plots are per
  session; changing a bus's decoder clears its plots. Hover over an ADC or CAN
  chart to inspect the nearest point. The footer summarizes the plotted points;
  on dense CAN traces these represent the retained envelope, not every frame.
- **ADC:** Select a board, ADC instance, and channel. Type a raw count from
  0 to 4095, or use the slider and step buttons (hold **Shift** or press
  **Up**/**Down** in the field for ±100/±1 steps). Press Enter in the count
  field or select **Apply ADC input**.
  The value is an input for future firmware conversions.
- **GPIO:** Select a board, port, and pin. **Low** and **High** drive the external
  input; **Release** removes the external drive. The active drive state is
  highlighted when port snapshots are available.
- **Labels:** Type an annotation under the selected ADC channel or GPIO pin and
  select **Save** or press Enter. Save an empty field to remove a label. Labels
  appear on matching trace events and are remembered by network name, board,
  peripheral, and pin or channel. They're stored on the client at
  `$XDG_CONFIG_HOME/fil/annotations` or `~/.config/fil/annotations`.
- **CAN:** Select a virtual bus, frame format, and hexadecimal ID. Enter
  hexadecimal data bytes with or without spaces (or leave the data field empty).
  Press **Tab** to move between ID and data, and **Enter** to inject.
  An accepted injection means the virtual bus accepted the frame; it does not
  indicate delivery or receiver acknowledgment. CAN FD requires a bus configured
  for immediate delivery.
- **Trace tab:** Choose All, ADC, GPIO, or CAN. Search within that category by
  source, event type, label, or payload. Select a row to inspect it or
  copy its details. **Hold** captures the most recent 512 events for scrolling
  and filtering while new events keep arriving. **Resume** returns to live data.
  **Copy CSV** exports all matching events in chronological order, including
  nanosecond timestamps, labels, and payloads. **Clear** clears both the snapshot
  and the live trace. Trace types must
  be enabled on the server; only `can_tx` is enabled by default. ADC samples
  appear when firmware converts, and GPIO output events report changes to the
  firmware's output data register.
- **Stop session:** Ask the simulator to finish and report its end reason. Closing
  the window disconnects the TCP client.

## Configure CAN decoding

Open **CAN → DBC…**, choose a bus, and drop a DBC file or paste its path and
select **Load**. **Remove** switches back to raw-only frames. A failed load
leaves the previous decoder in place. The console remembers the path per
network and bus and loads it again on startup. For the bundled node, use
`examples/sensor_node/sensor_node.dbc` on the `sensors` bus. `ronq gui` loads it
automatically when launching the bundled config. For a direct launch, pass
`fil-gui --dbc BUS=FILE` for each default decoder. A saved decoder or a saved
raw-only selection takes precedence.

The shared decoder supports standard and extended IDs, Intel and Motorola
integer signals, signed fields, scaling, offsets, units, `VAL_` labels, and
single-selector multiplexing. Floating-point signals and extended multiplexing
are unsupported and reported at load time. Short or unknown frames remain raw.
[`fil watch --dbc BUS=FILE`](watch_network.md) uses the same definitions.

## Launch with `ronq`

From the repository root, run `ronq gui` after building `fil-gui`. The checked-in
`ronq.toml` launches `fil-gui` directly on `configs/networks/sensor_network.json`
with the bundled `sensor_node` and `sensor_node_peer` firmware.

- Switch between `sensor_node` and `sensor_node_peer` in **CPUs** (1) and step
  instructions with **S** or **Step 1** / **Step 100**.
- On **Dashboard** (2), set **ADC1 channel 1** to `3000` or `1000` and watch
  the ADC trace and PA5 alarm.
- Drive **GPIOA pin 1** Low to disable the alarm, or High to re-enable it.
- On the `sensors` bus, inject classic CAN ID `321` with data `AC 0D` to set
  the alarm threshold to 3500. The node publishes the new threshold in the
  `320` status frame.

For another configuration:

```bash
FIL_GUI_CONFIG=path/to/board-or-network.json ronq gui
```
