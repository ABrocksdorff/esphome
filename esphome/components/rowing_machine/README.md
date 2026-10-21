# Rowing Machine

This component reads the reed or hall sensor of a rowing ergometer flywheel and
turns the pulses into rowing statistics: boat speed, split, power, stroke rate,
distance, work, and the shape of each stroke. The component itself is a
`binary_sensor` that is on while the flywheel is turning fast enough to count as
rower effort. The statistics are separate entities under the
`sensor`, `binary_sensor`, `text_sensor` and `button` keys.

> **Note:** This component is only compatible with the ESP8266.

## Configuration

```yaml
rowing_machine:
  name: Rowing Machine
  pin: D2
  magnets: 12

sensor:
  - platform: rowing_machine
    speed:
      name: Speed
    split:
      name: Split
    power:
      name: Power
    spm:
      name: Stroke Rate

binary_sensor:
  - platform: rowing_machine
    drive:
      name: Drive
    release:
      name: Release

text_sensor:
  - platform: rowing_machine
    force_curve:
      name: Force Curve

button:
  - platform: rowing_machine
    reset:
      name: Reset Session
```

### Required variables

- `pin` — the reed or hall sensor input. `GPIO16` and `GPIO17` cannot be used as
  pulse inputs.
- `magnets` (1..64) — the number of magnets on the flywheel. One magnet per
  revolution gives one pulse per turn; more magnets give a finer reading at low
  speed.

### Optional variables

- `internal_filter` (time, default `2ms`) — pulses shorter than this are
  ignored, which removes contact bounce.
- `timeout` (time, default `5s`) — how long without a pulse counts as stopped.
  After the timeout the session is treated as finished and the readings drop to
  zero.
- `speed_magic` (float, 1.0..3.0, default `1.727876`) — the distance the paddle
  wheel travels per flywheel revolution, in metres. For a 0.55 m wheel this is
  `0.55 * pi`. This is the main calibration knob: it scales speed, distance and
  power together.
- `power_magic` (float, 1.0..5.0, default `2.8`) — the cube constant behind
  power, `power = speed^3 * power_magic`. Raise it if the wattage reads too low.
- `max_deceleration` (float, 0.0..1.0, default `0.995`) — how fast the flywheel
  is allowed to slow down between two readings. A measured drop faster than this
  is clamped, which stops a mis-read pulse from producing a wild speed. Set it to
  `0.0` to turn the clamp off.
- `high_freq_loop` (boolean, default `false`) — run the main loop as fast as
  possible while rowing, so stroke phases are timed more exactly. Costs power
  and keeps the CPU busy.
- `debug` (boolean, default `false`) — log each stroke phase. Those lines are
  logged at debug level, so they also need `logger: logs: {rowing_machine: DEBUG}`.

## Entities

Add only the ones you need; unconfigured entities cost no RAM and no traffic.

### Sensors (`platform: rowing_machine`)

| Key | Meaning |
|---|---|
| `speed` | Boat speed in m/s |
| `split` | Seconds per 500 m |
| `power` | Watts |
| `distance` | Metres rowed this session |
| `work` | Watt-hours this session |
| `strokes` | Stroke count this session |
| `total_time` | Seconds of rowing this session |
| `drag` | Flywheel deceleration, the ergometer drag factor |
| `div_ratio` | Release time divided by drive time |
| `spm` | Strokes per minute |
| `drive_duration` | Drive phase length in ms |
| `release_duration` | Recovery phase length in ms |
| `drive_length` | Pulses during the drive, a proxy for stroke length |

### Binary sensors

| Key | Meaning |
|---|---|
| `drive` | On during the drive phase of a stroke |
| `release` | On during the recovery phase |

### Text sensors

| Key | Meaning |
|---|---|
| `force_curve` | One line per stroke: `{"p":pulses,"ms":ms,"N":force}` |
| `target` | The last passed split, `{"m":metres,"ms":ms}` |

### Buttons

| Key | Meaning |
|---|---|
| `reset` | Clears distance, work, strokes, session time and the stored drag |

The reset button starts a new session. It does not zero the pulse counter,
because stroke values are differences between readings and zeroing mid-stroke
would produce a wrong stroke length. It does re-seed the drag model and the
averages, so a new session is not measured against the previous one. Pressing
it while rowing is fine: the rowing and phase states are kept, the stroke in
progress is measured from the last pulse before the reset, and speed and power
keep their readings because the flywheel is still turning. The readings that
need a whole stroke (`spm`, `div_ratio`, `drive_duration`, `release_duration`,
`drive_length`) keep their last value until the next full stroke replaces them.

### What the entities hold at boot

The machine itself and the two phase sensors start off, and `speed`, `split`,
`power`, `distance`, `work`, `strokes`, `total_time` and `drag` start at their
first value (drag at its default of 300). `spm`, `div_ratio`, `drive_duration`,
`release_duration` and `drive_length` stay unknown until a full stroke has been
measured, because there is nothing to divide yet.

## How the numbers are made

- Pulses are counted in an interrupt handler, so a stroke is never missed while
  the main loop is busy.
- Flywheel rpm comes from the time between pulses. With several magnets the
  average over the last turn is used, which keeps the reading steady at low
  speed.
- Speed is `speed_magic / 60 * rpm * cbrt(-drag * 1000)`. Speed therefore rises
  with both flywheel speed and how hard the flywheel is being braked.
- Power is `speed^3 * power_magic`.
- Distance and work are time integrals of speed and power, accumulated with a
  trapezoid rule; no sensor objects and no heap allocation are involved.
- The drag factor is the rate at which the flywheel slows down during the drive.
  The first stroke has nothing to compare against, so drag appears from the
  second stroke on.
- Speed and power are smoothed with a small moving average. Both readings are
  published as zero as soon as the flywheel stops, instead of trailing off.

## Implementation notes

- Nothing is allocated on the heap after `setup()`. Averages and integrals are
  plain structs owned by the component, and the two text sensors format their
  JSON into fixed character buffers.
- The interrupt handler is placed in IRAM and keeps its work to reading the
  timer and counting a pulse.
- Pulse counting is a `volatile` counter shared between the interrupt handler
  and the main loop; the loop reads it once per pass.
- Timing uses the cached loop timestamp (`App.get_loop_component_start_time()`)
  rather than reading the clock again in `loop()`.

## If you used the earlier private version

This component was never part of an ESPHome release, so nothing needs migrating.
An early version kept every entity under the `rowing_machine:` key and named some
of them differently:

| then | now |
|---|---|
| entities under `rowing_machine:` | `sensor:`, `binary_sensor:`, `text_sensor:` and `button:` blocks with `platform: rowing_machine` |
| `total_power` | `power` |
| `total_work` | `work` |
| `total_strokes` | `strokes` |
| `drag_factor` | `drag` |
| `drive_indicator` | `drive` |
| `release_indicator` | `release` |
| `hf_loop` | `high_freq_loop` |

`debug` and `max_deceleration` could not be configured at all back then.
