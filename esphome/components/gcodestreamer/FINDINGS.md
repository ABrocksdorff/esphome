# GCodeStreamer — deferred findings

Audit snapshot on branch `agent-gcodestreamer` (tip `c2854677d`).
Issues found during review but deliberately left open, grouped by
severity. Kept here so a future pass can pick them up without redoing
the whole audit. Fixed items are not listed.

## Deferred design calls (real trade-offs, not bugs)

1. **`run_maintenance` gated in `loop()`** — `gcodestreamer.cpp:127` uses
   `if (now - maintenance_last_ >= TEN_SECONDS_MS)`. Per AGENTS.md, gates
   at 500 ms and above should use `set_interval`. 10 s and 5 s (debug)
   both qualify. Win: skip one compare + one subtract per loop pass;
   cost: a small callback structure per `set_interval`. Not applied
   because it interacts with `high_freq_.start()`/`stop()` timing and
   is only a small size win.

2. **`rx_buf_` sizing coupled to `buffer_size`** — `gcodestreamer.cpp:87`
   sizes RX memory as `buffer_size * (MAX_COMMAND_LENGTH + 1)` bytes.
   At the maximum config (64 lines, 96-byte lines) that's 6.1 KB heap
   alongside the 6.1 KB queue — about 12 KB total on an ESP8266 whose
   post-WiFi free heap is typically 30-50 KB. Options: add a
   `rx_buffer_lines` schema key defaulting to `min(buffer_size, 8)`, or
   use a fixed 4-line RX buffer with distinct handling when RX is full
   but the queue is not. Not applied because it risks regressing
   existing users who send bursts.

3. **`M117` swallow** — `gcodestreamer.cpp:357`. Deliberate
   workaround for Octoprint-style LCD-status lines; the workaround is
   already documented in the README. Not revisited.

## Cosmetic cleanups (no functional impact)

4. **Redundant in-class initializer** — `gcodestreamer.h:58`:
   `AsyncServer server_{0};` is overridden in the constructor's member
   init list on line 27 for every construction path. Remove the `{0}`.

5. **Redundant destructor** — `gcodestreamer.h:28`: `~GCodeStreamer() =
   default;` matches the compiler-generated destructor. Remove.

6. **`serial_line_[MAX_COMMAND_LENGTH + 1]{'\0'}`** — `gcodestreamer.h:90`.
   The `{'\0'}` sets index 0 to NUL; the remaining bytes are already
   value-initialized to zero. `{}` would express the same intent.
   Cosmetic only; current form is not wrong.

7. **`loops_` uint16_t wrap** — `gcodestreamer.h:88` /
   `gcodestreamer.cpp:133`. Only used inside `run_debug` output, so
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

9. **`;EXIT` ignores `no_exit_flag_`** — `gcodestreamer.cpp:338`.
   Explicit user disconnect should always work; `no_exit_flag_` only
   suppresses the auto-close in `run_maintenance`.

10. **`millis()` in the `onData` callback** — `gcodestreamer.cpp:66`.
   Correct: callbacks run outside loop ticks and there is no cached
   timestamp to use. Sub-tick resolution is desirable here.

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
- README: character limit corrected from 80 to 95, `network:` example
  replaced with `wifi:`, RX buffer sizing described, both TCP failure
  modes and the serial overflow warning documented.
