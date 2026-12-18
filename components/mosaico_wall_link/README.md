# mosaico_wall_link

ESP-IDF runtime for magnetic multi-screen ESP-Mosaico walls. Samples the dual BMM150 magnetometers and BMI270 IMU at 20 Hz behind a shared I2C bus lock, exchanges `'Q'` state and `'L'` decision frames over `mosaico_network`, runs the `mosaico_wall_layout` solver on a background task on the elected leader, drives directed neighbor pairing, and delivers unified events to the application.

See [`examples/magnetic_wall`](../../examples/magnetic_wall) for a complete example.

## Usage

```c
ESP_ERROR_CHECK(wall_sensor_bus_init());
ESP_ERROR_CHECK(nvs_flash_init());

wall_link_config_t cfg = {
    .network_id = 0x57414C4D,
    .channel = 11,
    .service_id = 0x574D, /* low byte must not be 'Q' (0x51) or 'L' (0x4C) */
    .use_sensors = true,
    .prefer_upright_flat = true,
};
wall_link_handle_t link;
ESP_ERROR_CHECK(wall_link_start(&cfg, &link));

wall_link_evt_t evt;
while (wall_link_receive(link, &evt)) { /* handle TOPOLOGY, ATTACHED, DETACHED, MESSAGE, CONTACTS, CALIBRATION, MOTION, TILT, AIR, DELIVERY */ }
```

## Calibration and persistence

- **Zero point (`sw_ref1`)**: lay a screen alone away from metal and double-click **BOOT**. A second take at 180° yaw cancels Earth/ambient fields and rejects local magnetic gradients.
- **Remembered seams (`sw_lay1`)**: proven seams are persisted per `network_id` and restored on startup (with a stationary motion guard across soft reboots).

## Kconfig

- `CONFIG_WALL_LINK_IMU_FLIP_X`: invert accelerometer X (and matching gyro Y/Z) if mounted orientation differs.
- `CONFIG_WALL_LINK_MAG_FORCED_VALIDATION`: trigger synchronized single-shot BMM150 conversions per 50 ms round.
- `CONFIG_WALL_LINK_MAG_FAST_Z`: reduce BMM150 `REPZ` from 14 to 2 for lower latency and active current.

Unit tests live under `test/`.
