# GCodeStreamer — deferred findings

Audit snapshot on branch `agent-gcodestreamer` (tip `db2a9ac19`).
Issues found during review but deliberately left open, grouped by
severity. Kept here so a future pass can pick them up without redoing
the whole audit. Fixed items are not listed.

## Deferred design calls (real trade-offs, not bugs)

1. **`run_maintenance` gated in `loop()`** — `gcodestreamer.cpp:131` uses
   `if (now - maintenance_last_ >= TEN_SECONDS_MS)`. Per AGENTS.md, gates
   at 500 ms and above should use `set_interval`. 10 s and 5 s (debug)
   both qualify. Win: skip one compare + one subtract per loop pass;
   cost: a small callback structure per `set_interval`. Not applied
   because it interacts with `high_freq_.start()`/`stop()` timing and
   is only a small size win.

2. **`rx_buf_` sizing coupled to `buffer_size`** — `gcodestreamer.cpp:91`
   sizes RX memory as `buffer_size * (MAX_COMMAND_LENGTH + 1)` bytes.
   At the maximum config (64 lines, 96-byte lines) that's 6.1 KB heap
   alongside the 6.1 KB queue — about 12 KB total on an ESP8266 whose
   post-WiFi free heap is typically 30-50 KB. Options: add a
   `rx_buffer_lines` schema key defaulting to `min(buffer_size, 8)`, or
   use a fixed 4-line RX buffer with distinct handling when RX is full
   but the queue is not. Not applied because it risks regressing
   existing users who send bursts.

3. **`M117` swallow** — `gcodestreamer.cpp:380`. Deliberate
   workaround for Octoprint-style LCD-status lines; the workaround is
   already documented in the README. Not revisited.

## Cosmetic cleanups (no functional impact)

4. **Redundant in-class initializer** — `gcodestreamer.h:59`:
   `AsyncServer server_{0};` is overridden in the constructor's member
   init list for every construction path. Remove the `{0}`.

5. **Redundant destructor** — `gcodestreamer.h:28`: `~GCodeStreamer() =
   default;` matches the compiler-generated destructor. Remove.

6. **`serial_line_[MAX_COMMAND_LENGTH + 1]{'\0'}`** — `gcodestreamer.h:92`.
   The `{'\0'}` sets index 0 to NUL; the remaining bytes are already
   value-initialized to zero. `{}` would express the same intent.
   Cosmetic only; current form is not wrong.

7. **`loops_` uint16_t wrap** — `gcodestreamer.h:90` incremented at
   `gcodestreamer.cpp:101`. Only used inside `run_debug` output, so
   wrap-around at 65536 loops (~17 minutes at the default 16 ms tick,
   less with `high_freq_`) is not user-visible unless `;DEBUG` is
   enabled. Widen to `uint32_t` if the debug counter ever looks wrong.

## Test coverage gaps (deliberate)

8. **No config-only reject test for non-ESP8266 platforms.** Considered
   `tests/components/gcodestreamer/validate.esp32-idf.yaml` but rejected:
   `esphome config` must exit 0 for validate-only files, and
   `cv.only_on(PLATFORM_ESP8266)` in `__init__.py:31` rejects on ESP32,
   so the file would fail. ESPHome's `validate.*.yaml` pattern is for
   exercising valid schema paths, not platform rejections.

## Intentional design choices (do not "fix")

9. **`;EXIT` ignores `no_exit_flag_`** — `gcodestreamer.cpp:361`.
   Explicit user disconnect should always work; `no_exit_flag_` only
   suppresses the auto-close in `run_maintenance`.

10. **`millis()` in the `onData` callback** — `gcodestreamer.cpp:70`.
   Correct: callbacks run outside loop ticks and there is no cached
   timestamp to use. Sub-tick resolution is desirable here. `millis()`
   also appears in `setup()` at `gcodestreamer.cpp:96` which is fine —
   setup runs once and there is no cached tick.

## Reference — audit coverage (already fixed)

Non-exhaustive list of what was addressed on this branch, so future
sessions do not re-flag these:

- Non-blocking serial reader state machine (was `timed_read_` /
  `read_line_into_`).
- Cached loop tick via `App.get_loop_component_start_time()` in `loop()`
  and `run_debug()`.
- Method-name trailing-underscore sweep.
- `port` and `buffer_size` moved to constructor parameters.
- Printer reset moved from boot to TCP connect/disconnect.
- `queue_push` defensive length clamp.
- `AsyncClient` `delete` on shutdown.
- `parse_trailing_uint` digit-run clamp before memcpy.
- `reset_state` no longer runs twice on TCP connect.
- TCP "line too long" vs "RX buffer full" split into
  `line_too_long_flag_` + `rx_full_flag_`.
- Serial overlong line now logs `Serial line too long` and drops the
  line; shared `end_serial_line()` helper.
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
  `an 3D-printer` → `a 3D-printer`.
- Restored trailing underscores on all protected methods. An earlier
  pass ("method-name trailing-underscore sweep") mistakenly treated
  the underscore as a field-only convention. `.clang-tidy` has
  `readability-identifier-naming.ProtectedMethodSuffix = '_'`, and
  `api/api_server.h`, `uart/uart_component.h`, etc. all follow the
  suffix on protected methods.
