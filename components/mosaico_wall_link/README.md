# `mosaico_wall_link`

ESP-IDF magnetic wall runtime for ESP-Mosaico (`include/mosaico_wall_link.h`).

## Overview

Start one wall with `mosaico_wall_link_start()`. It creates a layout engine,
starts the network with application-directed pairing and a 6 Mbps rate,
loads calibration and remembered seams from NVS, then starts the sensors
and worker tasks. Both BMM150 sensors must be available for exclusive use.
Calibration waits up to six seconds for IMU warmup and an uninterrupted
stationary measurement. A paired neighbor on any edge blocks the measurement.
An isolated bottom flip or a large change raises `MOSAICO_WALL_CAL_DIFFERS`.
A second consistent sample within 20 seconds confirms the new zero.

### Shared calibration

Each board stores one string in Vibe Mode shared information at
`sysmeta/shared/wall_zero` (partition, namespace, key). The format is
`v1,<right Y>,<right X>,<left X>` in µT. Applications can read it with
`mosaico_shared_get("wall_zero", ...)`. It uses one of the 16 user slots.
Deleting the key or resetting Vibe Mode clears the calibration. A missing or
invalid record requires a fresh calibration. Remembered seams remain in the
application NVS, under `sw_lay1`, scoped to the configured network.

Provide the `sysmeta` NVS partition in the application partition table and
initialize the default NVS for networking. The wall service initializes
`sysmeta` without erasing it. A write failure reports `MOSAICO_WALL_CAL_FAILED`.
The current measurement is still usable in RAM until restart.

### Runtime

Use `mosaico_wall_link_get_edges()` to refresh contact and joined edge masks
even if the event queue filled. A joined edge loses its bit when its contact
clears, even while the network is still updating its topology.

Wait for application calls, including blocking receives, to return before
calling `mosaico_wall_link_stop()`. It joins the sampler and solver before
stopping the network and releasing the sensors and queues. Discard the
handle even if teardown reports an error.

The default network ID is `0x4D57414C` and the service ID is `0x574D`. Use
peer v6 across the assembly. Unicast and broadcast accept up to **128 bytes**.
Unicast is acknowledged on admission to the wall event queue. The wall allows
400 ms after each submission for a routed ACK and retries up to five times.
A timeout means delivery was not confirmed. The receiver may have accepted
a message whose ACK was delayed or lost. Drain this
queue regularly to avoid delaying delivery.

- **Events & APIs**: Delivers typed `mosaico_wall_event_t` union events via `mosaico_wall_link_receive(..., timeout_ms)`, exposes `mosaico_network_snapshot_t`/`mosaico_network_node_t` directly, and uses `mosaico_edge_t` uniformly across swipe disambiguation (`mosaico_wall_link_edge_swipe()`), prompt edges (`mosaico_wall_link_prompt_edge()`), and neighbor events.
- **Board peripherals stay in the application**: Trigger zero-point calibration explicitly via `mosaico_wall_link_start_zero_calibration()` and suppress tilt chatter during haptic feedback via `mosaico_wall_link_mute_tilt()`.
- **Configuration**: `MOSAICO_WALL_LINK_CONFIG_DEFAULT()` defaults to channel `11` (`MOSAICO_WALL_CHANNEL`) and `tskNO_AFFINITY` for the solver task. Set `CONFIG_WALL_LINK_IMU_FLIP_X` in `menuconfig` if accelerometer +X is inverted.
- **Tests**: Unity unit tests live in `test/test_wall_link.c`.
