# Mosaico single-wire servo bus

Use the ESP32-S31 UART transport with your own packet format, or use the
portable FF FF codec with a different transport. Board power, GPIO selection,
port ownership, motion policy and display interactions belong to the application.

| Header | Responsibility |
| --- | --- |
| [servo_wire.h](include/servo_wire.h) | Half-duplex UART, direction turnaround and local echo |
| [servo_ff.h](include/servo_ff.h) | PING, register read/write, ID, length, checksum and status |
| [servo_encoder.h](include/servo_encoder.h) | Byte order, sign encoding and counts per revolution for a 16-bit position |
| [servo_hd1910.h](include/servo_hd1910.h) | HD-1910-C001 register map, model check and restricted writes |

## Read a position

The following snippet assumes an open `servo_wire_t wire` and a compatible
single-turn servo with ID 1. Use the register map and encoding for your own model.

```c
servo_ff_t bus = { .exchange = servo_wire_exchange, .context = &wire, .echo = true };
const servo_encoder_t profile = {
    .address = HD1910_POSITION, .order = SERVO_LE,
    .sign = SERVO_UNSIGNED, .counts_per_turn = HD1910_COUNTS,
};
int counts, tenths;
servo_ff_result_t result = servo_encoder_read(&bus, 1, &profile, 0, &counts, &tenths);
```

Consume the outputs only on `SERVO_FF_OK`. The decoder subtracts a zero
reference and reports tenths of a degree. It does not infer turns across
a single-turn wrap. The HD-1910-C001 multi-turn profile uses sign-magnitude.

## Transport contract

- Give a single task exclusive ownership from `servo_wire_init` through
  `servo_wire_close`. Zero-initialize the wire and use a free high-performance
  UART. The transport uses 8N1 and a fixed CPU frequency.
- Verify voltage compatibility and line bias independently. A high digital
  input alone cannot establish the return voltage. The receiver stays connected.
  With `driven = true` the transmitter drives during the request and returns to
  open drain after the stop bit. Use this only on a compatible, idle bus. With
  `false` the line stays open drain and requires a suitable pull-up.
- Keep each request within one FIFO and the 1 ms critical section budget,
  including 80 µs for turnaround. Receive waits run outside that section.
- Set `echo = true` for this transport. Other transports may strip the local
  echo and set it to false. The codec accepts up to 32 data bytes per read
  and 16 per write. ID 254 is restricted to PING on an isolated device.
- `SERVO_FF_SENT` means no write response was requested. Verify important
  changes by reading back. Generic writes have no model-specific checks.
  Confirm the model, mode, limits and torque behavior before adding a new adapter.

See the [complete dial example](../../examples/servo_bus_dial) for port selection,
session management, verified torque release and host tests.
