# GCode Streamer

This component implements a TCP-based relay between a 3D-printer-style serial
controller (via a UART bus) and a network client. It accepts GCode lines over
a TCP socket, forwards them to the serial device, and streams the serial
device's responses back to the client. It is also registered as a
`binary_sensor` (active while a TCP client is connected).

> **Note:** This component needs a `wifi:` or `ethernet:` entry. It uses the
> shared `socket` TCP listener instead of a platform-specific TCP library, and
> is compile-tested on ESP8266, ESP32, RP2040 and LibreTiny (BK72xx), which
> covers all three socket implementations.

## Configuration

```yaml
wifi:

uart:
  tx_pin: o_tx
  rx_pin: o_rx
  baud_rate: 115200

gcodestreamer:
  name: Printer Relay
  port: 1212
  buffer_size: 32
```

### Variables

- `wifi:` (or `ethernet:`) — required. The component auto-loads `socket`, which depends on `network`, which pulls in `mdns`; `mdns` validates against a network interface.
- `uart:` — required. The UART bus must have both `tx_pin` and `rx_pin`.

### Optional variables and internals

- `port` (integer, default `1212`): TCP port the component listens on.
  The Octoprint-style default is 1212 (as used by `pnwcs` plugins).
- `buffer_size` (integer, 16..64, default `16`): Number of queued send lines
  (send queue capacity). One command line is at most 95 characters; both the
  send queue and the TCP receive buffer are sized from this value and
  allocated at startup. Heap cost is `2 * buffer_size * 96` bytes:
  roughly 3 KB at 16 (default), 6 KB at 32, and 12 KB at the maximum of 64.
  An active TCP connection adds the socket's own buffers plus a 1 KB
  outgoing buffer the component fills before handing lines to the stack. On ESP8266, a free heap of ~20 KB is
  typical when `api`, `ota` and `mdns` are also enabled, and ~10 KB when
  `web_server` is active; leave headroom for the rest of the firmware
  before picking a value near the top of the range.

## Usage

Connect a TCP client to `<host>:<port>` and send GCode lines
(one per line, `\n`-terminated). Lines are sent to the serial device;
serial responses are relayed back. The standard printer `ok <n>`
handshake and line-number protocol are handled automatically,
including an optimistic resend policy when acknowledgements are missed.

On TCP connect and disconnect the printer is reset: heaters/fans are turned
off, X is homed, and the line-number counter is re-initialized. The printer is
not touched at firmware boot.

Only one client is served at a time. A client that connects while another one
is still connected waits in the network stack until the first one closes.

The component doubles as a binary sensor: it reports `on` while a TCP
client connection is active, so you can use it with `on_board` automations
and conditions.

### Control directives (sent from the TCP client, case-insensitive)

Lines starting with `;` are interpreted as control commands, not GCode.
Each toggle persists until the connection closes.

| Directive | Effect |
|---|---|
| `;RELAYIN` / `;NORELAYIN` | Prepend each printer response sent to the client with an extra `<ms> recv <line>` echo line |
| `;RELAYOUT` / `;NORELAYOUT` | Echo every command sent to the printer back to the client as `<ms> send <line>` |
| `;DEBUG` / `;NODEBUG` | Send a `<ms> dbug bs N qs N fh N ...` heartbeat to the client every 5 s |
| `;QUIET` / `;NOQUIET` | Stop forwarding printer responses to the client (`;RELAYIN`/`;RELAYOUT` still work when enabled) |
| `;EXIT` | Disconnect the TCP client (`Bye Bye`) |
| `;NOEXIT` | Suppress the automatic disconnect after 5 minutes of an idle, empty queue (one-way; `;EXIT` still works, and the "Printer off-line" close path is unaffected) |

## Implementation notes

- No heap allocation after `setup()`: the send queue is a fixed ring of
  `buffer_size` slots, and incoming data is staged in a separate fixed
  buffer of `buffer_size * 96` bytes. Together they cost
  `2 * buffer_size * 96` bytes of heap at runtime (see "Optional
  variables and internals" above).
- A TCP line longer than 95 characters is dropped with a `Line too long`
  warning; if the entire RX buffer fills with no newline, a separate
  `RX buffer full` warning fires.
- A serial line longer than 95 characters is dropped with a
  `Serial line too long` warning.
- `M117` (LCD message) commands sent by the client are filtered out and
  never forwarded to the printer.
- Free-heap statistics are included in the `;DEBUG` heartbeat.
