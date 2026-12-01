# Peripheral console

`fil-gui` is an optional raylib desktop client for [`fil serve`](serve_network.md).
It uses the Catppuccin Mocha palette and bundled Hack Nerd Font.

## Build and connect

Install raylib 5.5 or newer with its CMake package, then build both binaries:

```bash
cmake -S . -B build -DFIL_BUILD_GUI=ON
cmake --build build --target fil fil-gui
```

If raylib is installed in a custom prefix, pass `-DCMAKE_PREFIX_PATH=/path/to/prefix`.
The default build does not need raylib.

Start the service in one terminal. This example uses the committed test firmware:

```bash
./build/fil serve tests/fixtures/config/cli_smoke_network.json --transport tcp \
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

- **ADC:** Select a board, ADC instance, and channel. Set a raw count from
  0 to 4095 with the slider and step buttons, then select **Apply ADC input**.
  The value is an input for future firmware conversions.
- **GPIO:** Select a board, port, and pin. **Low** and **High** drive the external
  input; **Release** removes the external drive.
- **Labels:** Type an annotation under the selected ADC channel or GPIO pin and
  select **Save** or press Enter. Save an empty field to remove a label. Labels
  appear on matching trace events and are remembered by network name, board,
peripheral, and pin or channel. They're stored on the client at
  `$XDG_CONFIG_HOME/fil/annotations` or `~/.config/fil/annotations`.
- **CAN:** Select a virtual bus, frame format, and hexadecimal ID. Enter
  hexadecimal data bytes with or without spaces (or leave the data field empty).
  An accepted injection means the virtual bus accepted the frame; it does not
  indicate delivery or receiver acknowledgment. CAN FD requires a bus configured
  for immediate delivery. The fixture above has no CAN buses; use a board or
  network with a virtual CAN bus to try injection.
- **Live trace:** Choose All, ADC, GPIO, or CAN. Select a row to inspect it or
  copy its details. Scroll within the pane to review the most recent 512 events. Trace types must
  be enabled on the server; only `can_tx` is enabled by default. ADC samples
  appear when firmware converts, and GPIO output events report changes to the
  firmware's output data register.
- **Stop session:** Ask the simulator to finish and report its end reason. Closing
  the window disconnects the TCP client.

## Launch both processes with `ronq`

From the repository root, run `ronq gui` after building both binaries. The
checked-in `ronq.toml` runs the simulator in the background and opens the console
in the foreground. For another configuration or port:

```bash
FIL_GUI_CONFIG=configs/networks/per_vehicle.json FIL_GUI_PORT=5560 ronq gui
```
