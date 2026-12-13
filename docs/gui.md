# Peripheral console

`fil-gui` is an optional raylib desktop client for [`fil serve`](serve_network.md).
It uses the Catppuccin Mocha palette (`#1e1e2e` base), Source Sans 3 for controls
and Hack Nerd Font for data.

## Build and connect

Install raylib 5.5 or newer with its CMake package, then build both binaries:

```bash
cmake -S . -B build -DFIL_BUILD_GUI=ON
cmake --build build --target fil fil-gui
```

If raylib is installed in a custom prefix, pass `-DCMAKE_PREFIX_PATH=/path/to/prefix`.
The default build does not need raylib.

Start the service in one terminal. This example uses the bundled sensor firmware:

```bash
./build/fil serve configs/boards/sensor_node.json --transport tcp --refresh-ms 5 \
  --live-filter gpio_input --live-filter gpio_output --live-filter adc_sample \
  --live-filter can_tx --live-filter can_rx
```

Then connect from a desktop session:

```bash
./build/fil-gui
```

The default endpoint is `127.0.0.1:5555`. To connect to another listener, pass
the host and port, for example `./build/fil-gui 127.0.0.1 5560`. Use the
corresponding `--bind` and `--port` options on `fil serve`. The server accepts
either a board or network config, and the console discovers its target names
over the connection. Restart `fil serve` for another session.

## Controls

Use **1–6** to switch workspaces, **I** to hide or restore the sidebar, **/** to
focus search on Trace, CAN, or Inspect, and **H** to toggle Hold/Resume on those
tabs. These shortcuts are inactive while editing a text field. Mouse-wheel
scrolling cycles any hovered selector picker.

- **Pause / Resume** (Space): Pause the entire simulated network at a control
  boundary. Simulated time stays fixed while you inspect registers or change
  inputs. Resume continues from that point. The status changes to **PAUSED**
  when the server acknowledges the request.
- **Inspect** (6): Select a board and choose the CPU or a peripheral from the
  sidebar. Search by device or register name. The CPU view shows the sampled
  program counter, stack pointer, link register, general registers and xPSR.
  Select a row in **Sampled PC** to inspect an earlier sample, or **Copy** to
  copy the CPU register snapshot. The function
  name comes from the firmware ELF when symbols are available.
  Peripheral values come from stored register state without triggering read
  effects. Hardware-computed reads can differ from the stored value.
  Use **Up**/**Down** to step through peripheral registers and hover any bit cell
  to inspect its bitmask and previous state.
  The inspector samples the selected target up to ten times per wall-clock
  second. The timeline shows changes between the last 128 samples. Use **Hold**
  (**H**), **Earlier**/**Later** (**Left**/**Right**), or drag along the timeline
  to review them. **Latest**
  returns to live sampling. Reviewing samples does not rewind or stop the CPU.
  Switching targets clears the sample history. Sampling can miss brief changes.
  [CPU view](images/cpu-inspector.webp) · [Peripheral view](images/register-inspector.webp)

- **Dashboard:** See live GPIO, ADC, and CAN panes alongside the input controls.
  Use **Layout** to show, hide, or reorder panes and switch between grid and
  stacked layouts. The preview updates as you make changes. The choices are
  restored next time you open the console.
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

## Launch both processes with `ronq`

From the repository root, run `ronq gui` after building both binaries. The
checked-in `ronq.toml` runs the simulator in the background and opens the console
in the foreground. The default [sensor node](../examples/sensor_node/README.md)
runs with the checked-in ELF.

- Set **ADC1 channel 1** to `3000` or `1000` and watch the ADC trace and PA5 alarm.
- Drive **GPIOA pin 1** Low to disable the alarm, or High to re-enable it.
- On the `sensors` bus, inject classic CAN ID `321` with data `AC 0D` to set
  the alarm threshold to 3500. The node publishes the new threshold in the
  `320` status frame.

For another configuration or port:

```bash
FIL_GUI_CONFIG=path/to/board-or-network.json FIL_GUI_PORT=5560 ronq gui
```
