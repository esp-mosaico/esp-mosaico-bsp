# Single-wire UART in Motion Control

Register a UART header in the [Motion Control configuration](../README.md).
The board owns the GPIO and UART. Applications borrow a `servo_ff_t` and
select a servo ID and protocol. The port index and the servo ID are independent.

| Header | Responsibility |
| --- | --- |
| [servo_ff.h](../include/servo_ff.h) | PING, register read/write, ID, length, checksum and status |
| [servo_encoder.h](../include/servo_encoder.h) | Byte order, sign encoding and counts per revolution for a 16-bit position |
| [servo_hd1910.h](../include/servo_hd1910.h) | HD-1910-C001 register map, model check and restricted writes |

## Read a position

This assumes an open Motion Control handle named `board`, UART on SERVO1
and an HD-1910-C001 with ID 1 in single-turn mode. Include
`mosaico_module_motion_ctrl.h` and `servo_hd1910.h`.

```c
servo_ff_t *bus = NULL;
ESP_ERROR_CHECK(mosaico_motion_ctrl_get_servo_bus(board, 0, &bus));
const servo_encoder_t profile = {
    .address = HD1910_POSITION, .order = SERVO_LE,
    .sign = SERVO_UNSIGNED, .counts_per_turn = HD1910_COUNTS,
};
int counts, tenths;
servo_ff_result_t result = servo_encoder_read(bus, 1, &profile, 0, &counts, &tenths);
```

Consume the outputs only on `SERVO_FF_OK`. The decoder subtracts a zero
reference and reports tenths of a degree. It does not infer turns across
a single-turn wrap. The HD-1910-C001 multi-turn profile uses sign-magnitude.

## Transport contract

- Give one task exclusive access to the borrowed bus for each transaction.
  Do not free it, modify its transport or use it after closing the board.
  UART framing is 8N1 and the driver assumes a fixed CPU frequency.
- For a different packet format call `bus->exchange(bus->context, ...)`
  with space for the full TX echo plus any reply. For a different transport
  initialize a separate `servo_ff_t` with its own exchange callback and echo policy.
- Verify voltage compatibility and line bias independently. A high digital
  input alone cannot establish the return voltage. The receiver stays connected.
  With `drive_tx = true` the transmitter drives during the request and returns to
  open drain after the stop bit. Use this only on a compatible, idle bus. With
  `false` the line stays open drain and requires a suitable pull-up.
- Keep each request within one FIFO and the 1 ms critical section budget,
  including 80 µs for turnaround. Receive waits run outside that section.
- The registered bus sets `echo = true`. Other transports may strip the local
  echo and set it to false. The codec accepts up to 32 data bytes per read
  and 16 per write. ID 254 is restricted to PING on an isolated device.
- `SERVO_FF_SENT` means no write response was requested. Verify important
  changes by reading back. Generic writes have no model-specific checks.
  Confirm the model, mode, limits and torque behavior before adding a new adapter.

See the [complete dial example](../../../examples/servo_bus_dial) for port selection,
session management, verified torque release and host tests.
