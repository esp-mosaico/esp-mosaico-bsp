# Mosaico network service

`mosaico_network` combines the ESP-NOW transport, magnetic neighbor sessions,
link-state topology synchronization, shortest-path routing, and application
messages behind one API. Applications report confirmed physical contacts and
receive topology or application events. The service runs protocol timers and
forwards topology records.

The service supports up to 16 devices. A valid topology is a connected,
non-overlapping arrangement on the cardinal grid with at most one neighbor on
each physical edge. Physical edge admission allows only same-axis seams, so
connected devices use 0 or 180 degree relative rotation. Pose-inconsistent
cycles and overlapping device coordinates produce a topology
conflict and block application sends.

## Minimal integration

```c
#include "mosaico_network.h"

#define APP_SERVICE_ID 1

static mosaico_network_handle_t network;

static void network_event(
    const mosaico_network_event_t *event,
    void *user_ctx)
{
    (void)user_ctx;
    if (event->type == MOSAICO_NETWORK_EVENT_MESSAGE_RECEIVED &&
        event->data.message.service_id == APP_SERVICE_ID) {
        /* Copy or consume event->data.message.payload before returning. */
    }
}

void app_network_start(void)
{
    mosaico_network_config_t config = MOSAICO_NETWORK_CONFIG_DEFAULT();
    config.network_id = 0x12345678;
    config.event_cb = network_event;
    ESP_ERROR_CHECK(mosaico_network_start(&config, &network));
}

void app_edge_changed(mosaico_edge_t edge, bool present, uint32_t timestamp_ms)
{
    ESP_ERROR_CHECK(mosaico_network_set_contact(
        network, edge, present, timestamp_ms));
}
```

Use `mosaico_network_send()` for a routed unicast or
`mosaico_network_broadcast()` for best-effort broadcast. The application
payload is **0 to 128 bytes**. A service ID separates application protocols.
Peer v6 sends each routed frame in one ESP-NOW packet containing a 43-byte
peer header, a 36-byte network header and the actual application data.
An ACK is 79 bytes and a full message is 207 bytes.

Unicast uses bounded retries. If the radio is busy on the initial submission,
the message retains its pending slot for retry. An `ESP_OK` return indicates
acceptance for sending. A delivery ACK means that the destination
accepted the message into its receive queue. A full queue withholds the ACK
so the sender can retry through every hop. The destination acknowledges an
already accepted retry without queuing another copy while its ID is cached.
Up to eight unicasts may await acknowledgement. If the pending table is
full, `mosaico_network_send()` returns `ESP_ERR_NO_MEM` without queuing the
message. Retry after an outstanding delivery finishes.
The sender reports `MOSAICO_NETWORK_EVENT_MESSAGE_DELIVERED` or
`MOSAICO_NETWORK_EVENT_MESSAGE_FAILED` through the event callback.

By default, supply `event_cb` to receive messages. Set `message_admit` to
deliver application data directly to a nonblocking sink on the receive worker
in place of `MOSAICO_NETWORK_EVENT_MESSAGE_RECEIVED`. Copy the data before
returning true. Return false when the sink cannot accept it. Keep `event_cb`
for topology and delivery events. Stop the network outside callbacks after
all application calls have returned.

The peer receive queues, event queue and network context (including pending
retries and topology records) prefer byte-accessible PSRAM. They fall back to
internal RAM when needed. Queue control blocks and mutexes remain internal.

Every start creates a nonzero boot identity. Application duplicate suppression
uses the source device, boot identity, and message ID, so a restarted sender can
immediately reuse its message counter.

All devices in one assembly must use the same nonzero `network_id`, radio
channel, and firmware wire version. Different products or nearby independent
assemblies should use different network IDs. Public event callbacks are queued
and serialized on the internal protocol task and must not block. Event payload
storage is valid only for the duration of the callback. The raw-message callback
is a transport-context debug hook and may run concurrently.

The default `manage_wifi = true` starts Wi-Fi STA on the configured fixed
channel without connecting to an access point. Set `manage_wifi = false` when
the application already owns a started Wi-Fi driver. Startup verifies that the
existing primary channel matches `channel` and leaves the Wi-Fi mode unchanged.

## Assembly behavior

In automatic pairing mode, attach one new seam at a time and wait for the neighbor-attached event before
adding another seam to either device. Once identified, devices may form lines,
branches, cycles, grids, and rotated combinations. If several unidentified
neighbors are already present on one device, the magnetic edge observations do
not contain enough information to associate a radio identity with a physical
edge. The session manager rejects the ambiguous claim.

With `session.app_decides = true`, supply the expected peer and its physical
edge with `mosaico_network_expect_neighbor()` and report the local contact.
Use `mosaico_network_forget_neighbor()` to withdraw an expectation.

## Validation boundary

The Unity tests in `../mosaico_peer_link/test` exercise handshake, wire
length, topology, restart and routing behavior. Verify RF capacity, enclosure
variation and visual continuity on a physical assembly.
