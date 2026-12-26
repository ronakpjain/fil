# RPMsg on heterogeneous cores

`fil::soc` provides an RPMsg-compatible shared-memory messaging layer for
heterogeneous machines such as the i.MX 93 profile (`2× Cortex-A55 + Cortex-M33`).

## Layering

| Layer | Type | Responsibility |
| --- | --- | --- |
| Shared RAM | `HeterogeneousMachine::memory()` | Common physical memory visible to every core. |
| Carveout transport | `SharedMemoryRpmsg` | Fixed-layout A↔M rings carrying 512-byte RPMsg buffers. |
| Endpoint bus | `RpmsgBus` | Endpoint allocation, name service (address 53), and message dispatch. |

## Shared carveout

Allocate `SharedMemoryRpmsg::carveoutBytes(capacity)` bytes from shared RAM and
construct one transport per side over the same span:

```cpp
auto carveout = machine.memory().subspan(offset, SharedMemoryRpmsg::carveoutBytes(16));
fil::soc::SharedMemoryRpmsg a_link(carveout, 16, fil::soc::RpmsgSide::a_side);
fil::soc::SharedMemoryRpmsg m_link(carveout, 16, fil::soc::RpmsgSide::m_side);
fil::soc::RpmsgBus a_bus(a_link);
fil::soc::RpmsgBus m_bus(m_link, 2048U);
```

The carveout begins with a 32-byte header (`magic`, version, ring offsets,
capacity, reserved) followed by an A→M ring and an M→A ring. Each ring has
16-byte producer/consumer control plus `capacity` slots of 512 bytes. Slot
headers match the Linux RPMsg packet layout:

```text
src(u32) dst(u32) reserved(u32) len(u16) flags(u16) payload[len]
```

The transport is single-producer/single-consumer and deterministic; it is not
thread-safe across concurrent host threads. A zeroed region initializes the
header; invalid magic or mismatched capacity throws `std::invalid_argument`.

## Endpoints and name service

`RpmsgBus` allocates local addresses starting at its `address_base` (at least
1024). Give each side a disjoint range. `createEndpoint(name, callback)` sends a
name-service announcement (`name[32]`, `address`, `flags`) to endpoint 53;
`destroyEndpoint` announces removal. `poll()` drains received packets, updates
the remote endpoint table, and delivers payloads to local callbacks. Payloads
are limited to 496 bytes (`rpmsg_max_payload`).

## Related APIs

- `fil::soc::HeterogeneousMachine` — shared-RAM multicore scheduler.
- `SharedMemoryRpmsg` — raw transport (`send`, `receive`, `pending`, `capacity`).
- `RpmsgBus` — endpoints, name service, and dispatch.
- `configs/mcus/nxp_imx93.json` — heterogeneous i.MX 93 topology.

The shared-memory transport models messaging between bare-metal cores or
host-side emulation agents. `fil::cortexa::VirtioRpmsg` models the virtio-mmio
device (id 7, RX/TX queues, raw RPMsg packets) for a Linux guest; wiring it into
the default AArch64 machine device tree/CLI and a remoteproc loader is not yet
provided.
