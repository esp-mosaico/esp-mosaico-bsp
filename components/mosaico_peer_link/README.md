# Mosaico peer link

`mosaico_peer_link` provides the ESP-NOW transport, contact-session handshake,
and bounded 16-node topology model used by Mosaico interaction applications.
It depends on `mosaico_interaction` for physical edge types and topology rules.

Start with `MOSAICO_PEER_LINK_CONFIG_DEFAULT()`, call
`mosaico_peer_link_init()`, and release Wi-Fi/ESP-NOW resources with
`mosaico_peer_link_deinit()`. When `manage_wifi` is true, the component owns
the Wi-Fi lifecycle for the link.

All devices on a network must run peer protocol **v6**. Each ESP-NOW payload
contains a 43-byte header followed by exactly 0 to 164 bytes of peer data.
The receiver rejects a frame whose actual length differs from the declared
length. A contact heartbeat uses 43 bytes. The largest frame uses 207 bytes.
The network service reserves 36 bytes of peer data for routing.

With managed Wi-Fi, choose a channel allowed in the deployment region and
supply a two-letter country code for channels 12 and above. A single link
owns the ESP-NOW callbacks. Stop the link outside its receive callback.

Calls share one in-flight frame. Each submission waits up to 120 ms (plus
tick rounding) for the previous send callback and returns `ESP_ERR_TIMEOUT`
if the radio is still busy. A successful submission does not imply delivery.

The transport does not configure ESP-NOW encryption. Use
`examples/espnow_chat` for the minimal peer path and
`examples/magnetic_interaction_demo` for negotiated physical contacts.
