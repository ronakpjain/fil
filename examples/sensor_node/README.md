# STM32G4 sensor node

The firmware samples ADC1 channel 1 every 100 ms using SysTick. It drives the
PA5 alarm output high when the sensor reading reaches the threshold and PA1 is
high. The bundled board config supplies a simulated analog waveform and starts
with PA1 driven high. The alarm threshold starts at 2048.

The node sends a classic CAN frame on `sensors` with standard ID `0x320` after
each sample. The six data bytes are the 16-bit sample, 16-bit threshold, the
enable input, and the alarm output, in that order; both 16-bit values are
little-endian. To change the threshold, send standard ID `0x321` with two
little-endian bytes representing a value between 0 and 4095.

The checked-in ELF runs without a cross-compiler and targets the simulator's
STM32G4 model.

To regenerate it from the repository root:

```bash
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -std=c11 -Os \
  -Wall -Wextra -Werror -ffreestanding -fno-unwind-tables \
  -fno-asynchronous-unwind-tables -nostdlib \
  -Wl,--nmagic,--build-id=none,-T,examples/sensor_node/linker.ld \
  examples/sensor_node/startup.S examples/sensor_node/sensor_node.c \
  -o examples/sensor_node/sensor_node.elf
```
