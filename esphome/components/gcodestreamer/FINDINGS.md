# GCodeStreamer — audit findings

Audit snapshot on branch `agent-gcodestreamer`.
Items are grouped as fixed, wontfix (with rationale), or intentional
design choices. Kept here so a future pass can pick them up without
redoing the whole audit.

## Wontfix (real trade-offs, deliberate)

1. **`run_maintenance_` / `run_debug_` gated in `loop()`** — a 10 s /
   5 s gate could move to `set_interval` per AGENTS.md. Not worth the
   callback structure cost, and it interacts subtly with
   `high_freq_.start()` / `stop()` timing. Kept as a gated `loop()`.

2. **`rx_buf_` sizing coupled to `buffer_size`** — a separate
   `rx_buffer_lines` schema key would decouple queue depth from RX
   memory. Not worth the extra schema knob and mental model; heap
   cost is documented in the README so users pick a value knowingly.

3. **`M117` swallow** — deliberate workaround for Octoprint-style
   LCD-status spam. Documented in the README.

4. **`loops_` `uint16_t` wrap** — used only in the `;DEBUG` heartbeat
   output. Wrap-around at 65 536 loops is not user-visible unless
   `;DEBUG` is on for many hours. Not widened.

5. **No reject test for non-ESP8266 platforms** — `validate.*.yaml`
   files must exit 0 from `esphome config`; a file with
   `cv.only_on(PLATFORM_ESP8266)` on ESP32 would exit non-zero. The
   pattern is for exercising valid schema paths, not platform
   rejections.

## Intentional design choices (do not "fix")

6. **`;EXIT` ignores `no_exit_flag_`** — explicit user disconnect must
   always work; `no_exit_flag_` only suppresses the auto-close in
   `run_maintenance_`.

7. **`millis()` in the `onData` callback** — callbacks run outside loop
   ticks and there is no cached timestamp to use. Sub-tick resolution
   is desirable here. `millis()` in `setup()` is also fine (runs once).

## Reference — audit coverage (already fixed)

Non-exhaustive list of what was addressed on this branch, so future
sessions do not re-flag these:

- Non-blocking serial reader state machine (was `timed_read_` /
  `read_line_into_`).
- Cached loop tick via `App.get_loop_component_start_time()` in `loop()`
  and `run_debug_()`.
- `port` and `buffer_size` moved to constructor parameters.
- Printer reset moved from boot to TCP connect/disconnect.
- `queue_push_` defensive length clamp.
- `AsyncClient` `delete` on shutdown.
- `parse_trailing_uint` digit-run clamp before memcpy.
- `reset_state_` no longer runs twice on TCP connect.
- TCP "line too long" vs "RX buffer full" split into
  `line_too_long_flag_` + `rx_full_flag_`.
- Serial overlong line now logs `Serial line too long` and drops the
  line; shared `end_serial_line_()` helper.
- Primary disconnect callback deletes the `AsyncClient` and nulls
  `client_` synchronously, closing the same-tick reconnect race.
- Loop's `connecting_flag_` / `disconnecting_flag_` handling split into
  two independent `if` blocks with disconnect processed first, and the
  redundant `delete this->client_` removed from the loop branch. A
  same-tick reconnect (A disconnects, B adopts before loop runs) had
  previously hit use-after-free: connect branch skipped the disconnect
  flag via `else if`, and the next pass deleted B's AsyncClient.
- TCP flow control restored via `client->ackLater()` in onData and
  `client_->ack(consumed)` in `process_tcp_buffer_` after each line is
  consumed from `rx_buf_`. The modernization had dropped this pair, so
  ESPAsyncTCP auto-ACKed everything; a batch sender could then blow
  past `rx_capacity_` and get closed instead of being TCP-throttled.
- Same-tick reconnect no longer drops B's early TCP data. `rx_len_`,
  `rx_full_flag_`, and `line_too_long_flag_` are now cleared in the
  primary disconnect callback (drop A's leftovers synchronously), and
  `reset_state_` no longer touches rx state. Previously loop's
  disconnect branch's `reset_printer_` ran after B's data had already
  landed in `rx_buf_` and zeroed `rx_len_`, discarding B's input.
- README: character limit corrected from 80 to 95, `network:` example
  replaced with `wifi:`, RX buffer sizing described, both TCP failure
  modes and the serial overflow warning documented. `;EXIT` / `;NOEXIT`
  split into two table rows (they are not a toggle pair). Article typo
  `an 3D-printer` → `a 3D-printer`. Control-directive table corrected
  for what RELAYIN/RELAYOUT/QUIET actually do, and the M117 filter
  described as dropping client->printer commands.
- Restored trailing underscores on all protected methods. An earlier
  pass ("method-name trailing-underscore sweep") mistakenly treated
  the underscore as a field-only convention. `.clang-tidy` has
  `readability-identifier-naming.ProtectedMethodSuffix = '_'`, and
  `api/api_server.h`, `uart/uart_component.h`, etc. all follow the
  suffix on protected methods.
- Cosmetic: dropped redundant `~GCodeStreamer() = default;`, dropped
  the `AsyncServer server_{0}` default member initializer (the
  constructor init list always overrides it), and simplified
  `serial_line_[MAX_COMMAND_LENGTH + 1]{'\0'}` to `{}`.
