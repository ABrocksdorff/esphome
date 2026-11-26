# Rowing machine: machine setup and model

Design note for the `rowing_machine` component. Not user documentation (that lives in
`esphome/esphome.io`); drop it from the PR branch before opening the pull request.

Everything marked `⬜` is unknown and must be filled in. Everything marked `✅` is already
fixed by the code or by a default in `__init__.py`. `❓` means the code assumes something that
has not been confirmed on the real machine.

---

## 1. Machine as built

| # | Item | Value | How to measure |
|---|------|-------|----------------|
| H1 | Drive type: cord/chain + one-way clutch (freewheel)? | cord, the flywheel keeps turning| Look at the sprocket: does the wheel keep turning when the handle comes back? |
| H2 | Paddle wheel: outer radius `r_o` (m) | 0,27m| Tape measure |
| H3 | Paddle wheel: inner radius `r_i` (m) (hub, no blade) | 0,14m | Tape measure |
| H4 | Number of blades `N_b` | 2| Count |
| H5 | Blade shape, area of one blade `A_b` (m²), radius of its centre `r_b` (m) | 0,12x0,16m | Trace and weigh off paper, or width × length |
| H6 | Tank: inner radius `R_t` (m) | 0,3m | Tape measure |
| H7 | Tank: water depth `h` (m), water volume `V` (m³) | 0,055m | Know the fill line; `V = π R_t² h` if the tank is cylindrical |
| H8 | Baffles or any flow restriction in the tank? | no | Look. A baffle changes the model a lot (see §6) |
| H9 | Sprocket / drive radius `r_s` (m) — where the cord force becomes torque | 0.0575 m is the flashed default. The 370 mm circumference with a 2.25 mm cord put the cord centre-line at 60 mm, and every §11-§16 measurement below was made with that. Spiral wound, but it traverses the drum width during a stroke, so the radius is constant within a stroke and only drops 2.25 mm per full layer across many strokes | measured |
| H10 | Gear ratio wheel : sprocket (`1` = same shaft) | 1 | Count teeth, or turns |
| H11 | Magnets on the wheel `magnets` | ✅ schema, 1–64 | already configured |
| H12 | Sensor: reed switch / Hall, and the pulse polarity (low = magnet past?) | ❓ the code counts a pulse on a **long-enough low** level after a valid high | check the datasheet |
| H13 | Rotating masses on the wheel shaft: wheel material, flywheel? | ⬜ | see D1 for a way to measure the whole shaft inertia without a CAD model |
| H14 | Handle/cord mass, and does the cord stretch? | no | only needed for the force model in §9 |
| H15 | Tank open or closed? | ✅ closed cylinder, rounded ends, no hand access; blade tip clearance ≈ 30 mm | the water cannot be stirred from outside, so any swirl test has to be driven by the wheel itself, and a blade can pile water up in front of it |

### Wheel travel per revolution

`speed_magic` = metres of *boat* travel per wheel revolution. Default `✅` = `π × 0.55 m =
1.727876 m/rev`, i.e. it assumes a 0.55 m wheel and one revolution of boat travel per wheel
revolution.

- ⬜ Actual wheel circumference: `C = 2π r_o` = ____ m. <- It is, see numbers above
- ⬜ Does `speed_magic` mean the geometric circumference, or a fitted value that makes the
  reported split match a real boat / a reference erg? (C2's `m/rev` is a fitted value.) → a fitted to match real boat

---

## 2. Signal chain — what is actually measured

```
magnet past sensor → edge → firmware
```

The interrupt handler (`record_edge`) ignores an edge until the new level has held for
`filter_us_` (default `✅` 2 ms, floor 1 ms). A pulse is complete on the falling edge, so:

| firmware quantity | definition | units |
|---|---|---|
| `pulse_width_us` | time between two accepted **low** edges = one magnet gap | µs |
| `raw_rpm` | `60 000 000 / (pulse_width_us × magnets)` | rev/min |
| `total_pulses_` | count of accepted pulses, never reset | pulses |

Consequences worth knowing:

1. **Period, not frequency.** rpm is the *mean* over one magnet gap. With `magnets = 1` the
   mean already covers the whole drive+recovery cycle; with more magnets a gap can lie wholly
   inside the drive, so the code filters rpm (`EmaFilter`, `α = 0.6` per pulse) only when
   `magnets > 1`.
2. **Time attribution.** A gap spanning `[t₀, t₁]` is stamped at `t₁`, but its true instant is
   `(t₀ + t₁)/2`. While rpm is rising (drive) the reading therefore lags by half a gap; for a
   250 ms gap that is ~125 ms. For any drive-phase reconstruction shift the timestamps back by
   half the gap.
3. ⬜ Gap duration at a typical effort: `pulse_width_us` at your usual rpm, ____ ms. This is the
   sampling interval for everything below, and it sets how many points you get per release.
4. ⬜ Missed / extra pulse rate under bouncing or a slow magnet — check with `debug: true`.

---

## 3. Stroke phase model (as implemented)

The component splits each stroke on the slope of a straight-line fit of the filtered rpm over the last
`CYCLE_RATE_WINDOW_US` (150 ms) of accepted pulses, taken at every pulse:

- **drive ends / release starts** when that fit has the wheel braking harder than
  `CYCLE_CLOSE_RATE_RPM_S` (25 rpm/s); a drive also ends when the next pulse would take the cord past
  `MAX_DRIVE_CORD_M` (1.10 m), or after `MAX_DRIVE_DURATION_MS` (2000 ms) once the fit has turned over;
- **release ends / drive starts** when the fit has the wheel rising faster than `CYCLE_OPEN_RATE_RPM_S`
  (25 rpm/s) **and** the release has taken back `CYCLE_RELEASE_FRACTION` (30 %) of the lift the last
  counted drive gave the wheel, never less than `CYCLE_MIN_RISE_RPM` (15 rpm). The first drive of a spell
  has no lift behind it, so it opens on the rise alone;
- **a counted stroke is not the same thing as a phase flip**: the drive must also have lifted the wheel by
  `CYCLE_MIN_RISE_RPM` (15 rpm) or `CYCLE_MIN_RISE_FRACTION` (10 %) of its own trough, and paid out at
  least `MIN_DRIVE_CORD_M` (0.50 m) of cord, and it is only credited once the next drive opens;
- each phase is timed to the pulse that opens the next one, not to the pulse that spotted it: the drive
  runs from its first pulse to the one that ends the pull, the release from that pulse to the one before
  the next catch is spotted. Neither counts a gap the other already counted, so `drive + release` is the
  whole cycle between two catches;
- a gap without pulses longer than `timeout` (default `✅` 5 s) ends the session;
- stroke statistics: `drive_duration`, `release_duration`, `div_ratio = release/drive`,
  `stroke_rate = 60000/(drive+release)` spm, `drive_length` in metres of cord paid out
  (pulses × 2π r_s / magnets; one turn = 2π × 0.0575 m = 0.3613 m, so 0.0226 m per pulse at 16 magnets).

`⬜` Typical drive length (ms), release length (ms), stroke rate (spm): ____ / ____ / ____
`⬜` Typical pulses per stroke, and rpm at catch, at finish of drive, at the next catch:
____ / ____ / ____

---

## 4. Model as implemented today

All numbers are from `rowing_machine.h` / `.cpp`. `rpm` = filtered rpm, `λ` = `drag_filter_`
value (negative), `m` = `speed_magic_`. The `k · v³` watts of (3) were deleted 2026-11-24; the
machine's only watts are now `Zugleistung`, `F · v_cord` of §15.

```
(1)  λ  = ln(rpm_end / rpm_start) / Δt_ms                 [per ms]  ← whole release
(2)  v   = (m / 60) · rpm · (−1000·λ)^(1/3)               [m/s]
(3)  P   = k · v³                                          [W]  ← deleted 2026-11-24, see §15
(4)  drag sensor = −λ · 1 000 000                          [unitless]
(5)  distance = ∫v dt (trapezoid),  work = Σ the drive joules of §15 (Wh)
```

`rpm_start` is the filtered rpm at the end of the drive, `rpm_end` the filtered rpm at the end
of the release, so (1) uses the **whole** release, endpoints only.

Substituting (2) into the deleted (3), the speed stage cancels and the power it reported was one
monomial:

```
P = k · (m/60)³ · 1000 · (−λ) · rpm³
```

With the constants it had then (`k = 2.8`, `m = 1.727876`) that is

```
P[W] ≈ 6.687e-2 · (−λ) · rpm³        at λ = −3.0e-4 →  P ≈ 2.01e-5 · rpm³
v[m/s] ≈ 0.028798 · rpm · (−1000λ)^(1/3)   → at λ = −3.0e-4,  v ≈ 0.01928 · rpm
```

| rpm | v (m/s) | split (s/500 m) | P (W) of the deleted (3), at λ = −3e-4 |
|-----|---------|-----------------|----------------------------------------|
| 150 | 2.89 | 173 | 68 |
| 200 | 3.86 | 130 | 161 |
| 250 | 4.82 | 104 | 313 |
| 300 | 5.78 | 87 | 542 |

Smoothing on top of this: `speed` is passed through a time-based EMA with a time constant of
`5000 ms`, i.e. roughly 3-5 stroke cycles. `λ` itself is an
EMA with `α = 0.3` per stroke (≈ 3-10 strokes of memory).

`⬜` Sanity anchor: for a known effort, what does a reference erg say — split, watts, stroke
rate? ____ / ____ / ____  (this is what `speed_magic` must be tuned against; the watts it used to
tune are §15's)

---

## 5. Physical model of *this* machine

The flywheel is a paddle wheel in a round water tank, so there are two rotating bodies, not
one: the wheel, and the body of water in the tank that the paddles gradually set into motion.

| symbol | meaning | SI units | value |
|---|---|---|---|
| `ω_p` | paddle wheel angular velocity | rad/s | measured (convert from rpm: `ω = 2π rpm/60`) |
| `ω_w` | mean angular velocity of the water swirl | rad/s | ⬜ never measured — see §8 |
| `I_p` | moment of inertia of wheel + shaft + magnets + sprocket | kg m² | ⬜ (D1) |
| `I_w` | effective moment of inertia of the swirling water | kg m² | ⬜ (D2) |
| `c` | coupling coefficient, quadratic in the **relative** speed | kg m² | ⬜ (D3) |
| `b`, `n` | wall/viscous loss of the swirl, `τ_wall = b ω_w^n` | kg m² (n=2) / — | ⬜ (D4) |
| `τ_d(t)` | drive torque from the rower's pull | N m | ⬜ (D5) |
| `F(t)`, `v_cord` | cord force and cord speed, `τ_d = F r_s` | N, m/s | ⬜ (D5) |

### 5.1 Equations of motion

```
I_p dω_p/dt = τ_d(t) − c (ω_p − ω_w) |ω_p − ω_w|            (drive: τ_d > 0, release: τ_d = 0)
I_w dω_w/dt =        c (ω_p − ω_w) |ω_p − ω_w|  − b ω_w^n
```

The resisting torque depends on the speed of the blades **relative to the water**, not on the
speed of the blades relative to the tank. At the start of a piece the water is at rest, so the
blades bite hard. As the vortex builds, `ω_w → ω_p`, the relative speed collapses and the
machine stops resisting — that is the momentum effect described in §1 of the discussion, and no
single-body model can express it.

First-order estimate of `c` from blade geometry (flat-plate drag, `C_D ≈ 1.1–2.0`, water
`ρ = 1000 kg/m³`):

```
c ≈ ½ ρ C_D Σ_j A_j r_j³     → for N_b identical blades at radius r_b:  c ≈ ½ ρ C_D N_b A_b r_b³
```

Upper bound for `I_w` if the whole tank rotated as a solid body (`m_w = ρV`):

```
I_w ≤ ½ m_w R_t²
```

Only part of each blade's arc is under water: with `h = 0.055 m` against `r_o = 0.27 m` the
wetted arc is `2·acos((r_o − h)/r_o) = 74.4°`, i.e. **21 % of the revolution**. So `c` above has
to be scaled by that fraction, and the torque arrives as one sharp pulse per blade per
revolution rather than continuously. Tip speed is 2.8 m/s at 100 rpm and 5.7 m/s at 200 rpm,
against 55 mm of water — splashing is not a corner case.

`✅` `c` from blade geometry fully immersed 0.10–0.33 kg m²; with the 21 % wetted arc
**0.02–0.07 kg m²**. `✅` `I_w` solid-body bound = ½ · 15.6 kg · 0.30² = **0.70 kg m²**.

### 5.2 Power accounting (what "power" could mean)

```
rower            P_row  = τ_d ω_p
wheel kinetic    d/dt (½ I_p ω_p²) = τ_d ω_p − τ ω_p        with τ = c(ω_p−ω_w)²
slip heat        P_slip = τ (ω_p − ω_w)     ← heat at the blades
swirl kinetic    d/dt (½ I_w ω_w²) = τ ω_w − b ω_w^(n+1)
wall heat        P_wall = b ω_w^(n+1)
```

Identity: `P_row = d/dt(½I_pω_p² + ½I_wω_w²) + P_slip + P_wall`.

Over one whole stroke cycle, once the machine is in a steady state (both `ω_p` and `ω_w` return
to the same value each stroke), the kinetic terms integrate to zero and

```
⟨P_row⟩ = ⟨P_slip⟩ + ⟨P_wall⟩
```

which is the figure an erg should report, because in a steady state all of it is heat and it is
the only figure that is independent of the storage terms.

`⬜` Is `P_wall` (the swirl grinding against the tank) negligible next to `P_slip`? For a baffled
tank yes, for a smooth round tank probably not. Evidence: does the rpm of the wheel keep
drifting up over a long steady piece? ____

### 5.3 Closed forms for the release (the only phase with a clean solution)

During the release `τ_d = 0`. If the swirl does not change appreciably during one release
(release duration ≪ swirl time constant — check with the numbers from §3):

```
u = ω_p − ω_w      →     1/u(t) = 1/u₀ + (c/I_p) t
```

so **the reciprocal of the relative speed is a straight line in time**, with slope `c/I_p`.
`ω_p(t)` approaches `ω_w` as a horizontal asymptote — the water carrying the paddle along.

If instead the torque were linear in speed, `τ = c₁(ω_p − ω_w)`, the decay would be
exponential and `ln ω_p` would be the straight line. The code currently assumes that second
shape (see §6).

Two unknowns per release (`c/I_p` and `ω_w`) need at least three samples; the code takes two.

---

## 6. Why the current formulas are biased

**(a) Wrong decay shape.** `calc_log_rate` fits an exponential, which is the signature of
`τ ∝ ω`. The power the code then computes, `P ∝ (−λ) rpm³`, is the signature of `τ ∝ ω²`. The
two halves of the model disagree. With true quadratic drag the log-rate grows with the rowing
effort even though the physical drag coefficient has not moved. Simulated, 2 s releases, one
fixed `c/I_p`:

| release | measured log-rate | reciprocal slope (the constant) |
|---|---|---|
| 100 → 86 rpm | 7.7e-5 | 8.33e-7 |
| 150 → 120 rpm | 1.12e-4 | 8.33e-7 |
| 250 → 177 rpm | 1.74e-4 | 8.33e-7 |
| 350 → 221 rpm | 2.30e-4 | 8.33e-7 |

Rowing harder nearly doubles `λ`: speed is inflated by `(2.06)^(1/3) ≈ +27 %`, power by
`≈ +106 %`.

**(b) Wrong body.** The endpoints bracket the whole release, and the end of the release is
exactly the region where `ω_p → ω_w` and the decay flattens. That pushes the measured `λ`
down, which drags the reported speed (`∝ λ^(1/3)`) and power (`∝ λ`) down with it.

**(c) Drift inside a piece.** `ω_w` grows over minutes of steady rowing, so the drag sensor
should trend down over a long piece. That is physics, not a fault. `⬜` Measure it: 10 min at a
steady rate, log `drag` — start value ____ , end value ____ , shape (monotone / noisy /
plateau) ____.

**(d) Closed: the deceleration floor is the measured coast table.** `clamp_rpm_` used to floor rpm at
`max_deceleration · rpm · exp(λ Δt)` — single body and exponential — with `λ` the average over
the whole spell. It did bite on a real fast drop (a host test lifts 560.7 to ≈588 rpm). Two
problems: the assumed shape is wrong (§6a) and the `λ` it used is taken from the flattest part
of the release, so it is already too small in magnitude. A too-small `|λ|` puts the floor close
to the previous rpm, ordinary deceleration gets lifted towards it, and because the lifted rpm
feeds the next release measurement the drift can compound until the flywheel looks frictionless.
`⬜` Observable that separates this from (c): over one long steady piece, does the reported
`drag` fall (swirl physics, (c)) or climb (clamp compounding)? ____

The floor is now `max_deceleration · (rpm_prev − D(rpm_prev) · Δt)`, with `D` the measured
coast-down table of §12 read at the previous clamped rpm and scaled by `drag_scale`. Same knob
semantics: `max_deceleration` still multiplies the floor and `0` or below still switches the clamp
off. `calc_rpm_after_rate` went with the exponential; `calc_log_rate` and the drag average stay,
they still feed the `drag` sensor and `calc_speed`.

A/B on the two field captures, replayed faithfully (device ms plus the logged `width_us`):

| capture | strokes | clamp fires | biggest lift |
|---|---|---|---|
| 20 pulls | 20 either way | 2064 → 1981 of 3044 | 39.3 → 32.3 rpm |
| 10 pulls | 9 either way (the merge defect is untouched) | 1138 → 1141 of 1680 | 37.9 → 36.0 rpm |
| block 3, 20 counted pulls | 20 either way | 2073 → 2003 of 3051 | 33.2 → 29.9 rpm |

Split by wheel speed, the cut lands where this section's complaint was: 1088 → 983 lifted edges
and 39.3 → 32.3 rpm in the 150-225 rpm band, 232 → 198 edges and 24.6 → 23.9 rpm above 225. Below
75 rpm the clamp fires more often than it did (53 → 108 of 138 edges on the 20-pull capture),
because the exponential excuses `|λ| ω` ≈ 15 rpm/s at 70 rpm where the plateau measures 3.3-4.4
rpm/s across 12.5-37.5 and 9.2-11.9 at 62.5-75. It is still only cancelling artefacts there: the
biggest lift under 75 rpm is 7.1 rpm off a single edge, about 141 rpm/s, more than ten times what
the free flywheel does at that speed. No measured coast is being turned into a hold.

The committed fixtures that pinned the exponential moved, and none of them moved a stroke, a newton
or a cord bound: two cords one pulse quantum shorter (0.5429 → 0.5193 m, 0.948 → 0.9258 m), the
shortest counted drive of the metronome capture 0.768 → 0.677 m (still a 30-edge pull, far above
`MIN_DRIVE_CORD_M`), the broken-cycle replay's published rate 21.9 → 26.3 per minute with its six
strokes unchanged, and one more answered pulse of the recorded 10 kg rig session allowed to come
back off pin (16.4 N at 78.6 rpm; the worst reading is still -31.6 N). One scripted fixture had
to be retuned rather than re-pinned: its release coasted at 250 rpm/s at ~900 rpm, which is
faster than the 162 rpm/s the table measures at its steepest, so the clamp was right to lift it.

**Closed: the on-device A/B while rowing.** Someone rowed the machine both ways on one capture
(`ab-5aa71dbb1.RAW.jsonl`: run A with the table floor, run B with `max_deceleration 0`), and the
only clean effect the clamp has while rowing is the one the offline replay predicted — it lengthens
the measured cycle, and that lengthening is what makes the published **stroke rate** read true.
Counting the recorder's own stroke-count rises gives the rowed cadence; comparing it to the
published `schlagzahl` over each run:

| run | rowed cadence (median gap) | true spm | published `schlagzahl` median | published − true |
|---|---|---|---|---|
| A, floor ON | 3.25 s | 18.5 | 18.0 | **−2.6 %** |
| B, floor OFF | 3.02 s | 19.9 | 25.4 | **+27.7 %** |

With the floor the reported rate sits a couple of percent off a person rowing to it; without it the
same effort reports about 28 % too fast. The floor is also what keeps a stroke from being **missed**:
run A counts 20/20, but run B without the floor counts only **19/20** — one full pull fails the lift
gate on a wheel the missing floor leaves spinning fast (troughs 210–240 rpm). So the floor is not just
keeping the rate honest, without it the machine also loses a stroke. The per-pulse `kraft` newtons
and `drivelength` are read off raw rpm and edge counts, so the clamp cannot move *those*; `zugleistung`
as published **was** clamp-dependent through a second path, measured 2026-11-24
(`specs/rowing-machine/zugleistung-clamp-invariance.md`, CPP-ZUGLEISTUNG-001): `remember_rpm_`'s negated
marker let the clamp decide which pulses earned a newton at all, because above ~140 rpm at sixteen
magnets the force ring cannot span the 700 ms window and falls back to the oldest - flagged - entry.
At the shipped floor a median 52 % of a drive's pulses produced no newton, so the published watts sat
at 0.44× (0.29-0.76) their own clamp-free value and the A/B watts gap was mostly that, not effort
(+230 W guard vs +14 W effort vs +10 W window, sign 11/11).
**Closed the same day (CPP-FORCERING-001):** the fallback now subtracts the raw reading the ring holds
(§15), so on the same capture the pulses earning none fell to ~1 % and the watts to 0.94× of the
clamp-free value (0.97× at 200-250 rpm). One clamp path into the published watt remains, and it is the
small one: the joule total is summed over a phase window and a denominator that ride the clamped and
filtered trend, worth 0.78-1.03× at matched drives. Speed, cube-power and
`drag` do not separate cleanly at this sample size (confounded by the run-to-run effort). Full
write-up: `specs/rowing-machine/ab-rig-analysis-2026-11-23.md`. This is now held in firmware by the
host test `TheDragFloorIsWhatMakesTheStrokeRateReadTrue`: replay the run-B edges both ways and the
default (floor on) must stay within 10 % of the cadence the raw edges imply, while floor-off
overshoots by over 20 %.

Two gaps in the floor are still open, unchanged by this A/B: above ~240 rpm the table is an
extrapolation (§12), and the 50 and 62.5 rpm entries are still the old grid's 6.5 and 9.2 pending a
pulley-rig measurement that separates the coast from the engaged-cord torque.

**(e) Closed: the curve stream's `N` field was not a force.** `curve_force_` was
`(P_now − P_prev)/Δt_ms · 1000`, i.e. watts per second. It has been deleted; the stream's `F` field
and the `handle_power` entity (§15) are the newton and the watt figures now.

**(f) Convex averaging.** The 5 s EMA is applied to `rpm³`, and averaging a cube is not the cube
of the average, so a variable stroke rate reads high. The honest cycle-average power is already
there: `Δwork / Δtotal_time` from the two integrators.

---

## 7. Parameter identification — experiments to run

Each experiment names the symbol it identifies. Do them in this order; E1 and E2 give most of
the model.

**E1 — cold free decay (identifies `c/I_p`, `ω_w`).** With the water still, spin the wheel up by
hand (pull the cord, then let it run) and record rpm per pulse against time for the whole coast.
Plot `1/(rpm − rpm_swirl_guess)` against time. `⬜` slope = ____ → `c/I_p`. `⬜` the time at
which rpm stops falling = `ω_w` (as rpm: ____).

**E2 — swirl spin-up and decay (identifies `I_w`, `b`, `n`).** Row at a constant rate for 10 min,
stop, and keep logging rpm per stroke. `⬜` rpm trend while rowing: ____. `⬜` rpm decay after
stopping, and its time constant: ____. Swirl time constant `τ_w ≈ I_w ω_w / (b ω_w^n)`;
`n = 1` gives an exponential tail, `n = 2` a `1/t` tail.

**E3 — known-mass test (identifies `I_p`, and checks the clutch).** Hang a known mass `m_x` on
the cord/handle, let it fall, and record the ramp of rpm: `a = m_x g r_s / (I_p + m_x r_s²)` so
`I_p = m_x r_s² (g/a − 1)`. `⬜` mass ____ kg, `⬜` measured acceleration ____ rad/s²,
`⬜` `I_p` ____ kg m².

**E4 — relative-speed check (identifies how much the swirl matters).** Compare the release decay
right after a stop (water still swirling fast) with the same rpm release at the start of a
session (water still). `⬜` release decay from the same rpm, water still vs water moving:
____ vs ____.

**E5 — split calibration (fixes `speed_magic`).** Same effort on this machine and on a reference
erg or a real boat. `⬜` reference split ____, this machine's split ____, at ____ spm.

**E6 — closed by deletion (2026-11-24).** This identified the `k` of the `k · v³` watts, and those watts
are gone: against a force-model-free reference they sat at 0.07-0.17× in every rpm band and never
converged, the constant being unanchored so the cube cannot catch up at any speed
(`specs/rowing-machine/leistung-vs-zugleistung-2026-11-24.md`). The watts anchor is now the pulley rig's
known force times cord speed (§15-§16).

---

## 8. Instrumentation

Gaps 1-3 are closed on this branch (commit "Stream a sample for every flywheel pulse"): the text
sensor registered under `text_sensor:` now emits one sample per accepted pulse, in every phase,
including a hand-spun coast where the phase machine never transitions, capped at one sample per
`CURVE_MIN_INTERVAL_MS` = 25 ms.

```
{"p":2,"ms":420,"rpm":272.7,"gap":220,"drive":0}
```

| field | unit | meaning |
|---|---|---|
| `p` | pulses | pulses since the phase named by `drive` opened |
| `ms` | ms | time since that phase opened, measured between accepted pulses (in a cold coast it counts from boot) |
| `rpm` | rev/min | **raw** over this gap: `60 000 000 / (pulse_width_us × magnets)`, before the EMA and before the clamp. True instant is the middle of the gap → shift each sample back by `gap/2` |
| `gap` | ms (1 ms resolution) | time from the previous accepted pulse, the same interval `rpm` covers. Elapsed time = `t₀ + Σ gap`, so x has ±1 ms per sample |
| `drive` | 0/1 | 1 = drive, 0 = release. The pulse that flips a phase sends the boundary marker instead of a stream sample, and that marker carries the same `rpm`/`gap`/`drive` |

To log it, register the stream text sensor (registering it is what turns the stream on):

```yaml
text_sensor:
  - platform: rowing_machine
    force_curve:
      name: Flywheel stream
```

and for E1 raise the component's `timeout` (schema allows up to 15 minutes) so a slow coast is not
cut off as a stop. Then `esphome logs` and keep the lines containing `{"p":`.

Fits straight off those fields:

- **E1**: plot `1/(rpm − rpm_w_guess)` against `Σ gap`. The slope is `c/I_p`; the flat tail of
  the coast is `rpm_w`.
- **E2**: stroke by stroke, the rpm minimum just before each drive is the `rpm_w` proxy — it
  underestimates the swirl (the paddle has been coasting the whole release), but its *trend* over
  10 minutes is the spin-up curve.

4. **`ω_w` still has no direct measurement.** Everything above infers it from the paddle.
   `⬜` Any way to see the water itself — a float, a second reed switch on a loose paddle, a dye
   stripe on the tank wall? ____

---

## 9. Candidate model revisions

Ranked by what they cost, not by ambition. Option 1 + 2 is the minimum that is self-consistent
with §5.

1. **Decay shape.** Replace the log-rate with the reciprocal-of-relative-speed slope, and the
   matching extrapolation for the deceleration floor:
   `rate = (1/(rpm_end−ω_swirl) − 1/(rpm_start−ω_swirl))/Δt`,
   `rpm_after = rpm / (1 + rate·rpm·Δt)`. Costs one function pair, a retuned `DEFAULT_DRAG` and
   `DRAG_SENSOR_SCALE`, and the four `CalcLogRate` tests. Fixes (a). Only the decay shape is left
   here: the deceleration floor half of this was settled differently, by the measured coast table
   (§6d).
2. **Measure window.** Take the rate from the **first ~400 ms of the release** instead of the
   whole release, where the swirl has barely moved. Costs one constant and one rpm/time
   snapshot. Fixes most of (b), and makes (1) much less sensitive to a bad `ω_swirl`.
 3. **Boat law.** `P = a v + b₂ v² + c₂ v³` instead of `k v³` — dead with the `k v³` watts E6 was to
    tune (E6 closed by deletion, 2026-11-24). Option 4 is the route that was taken instead.

4. **Inertia path / real force curve.** With `I_p` from E3 and `c` from E1, the drive phase gives
   the real handle force directly: `F(t) = (I_p dω_p/dt + c(ω_p−ω_w)²)/r_s`, and the honest
   cycle power `⟨τ_d ω_p⟩`. Costs `I_p`, `r_s`, `ω_swirl` as new inputs and a drive-phase
   sampler; §15 is that route, taken, and §16 supplied the `I_p`.
5. **Two-body state.** Track `ω_w` as a state and integrate `I_w dω_w/dt = …` in the loop. Needs
   `I_w`, `b`, `n` identified (E2) — only worth it if E4 shows a large still-vs-moving gap and
   there is no baffle.

---

## 10. Constants appendix (firmware units)

| constant | value | units |
|---|---|---|
| `DEFAULT_SPEED_MAGIC` | 1.727876 | m per wheel revolution |
| `DEFAULT_MAX_DECELERATION` | 0.995 | rope above the drag floor, 0 disables the clamp |
| `DEFAULT_DRAG` (λ seed) | −3.0e-4 | ln(rpm) per ms |
| `DRAG_SPEED_SCALE` | 1000 | inside `(−λ·1000)^(1/3)` |
| `DRAG_SENSOR_SCALE` | 1e6 | drag sensor = `−λ·1e6` (boot reading 300 — not Concept2's drag factor) |
| `SPEED_SMOOTHING_MS` | 5000 | EMA time constant |
| `RPM_FILTER_ALPHA` / `DRAG_FILTER_ALPHA` / `DURATION_FILTER_ALPHA` | 0.6 / 0.3 / 0.3 | per pulse / per stroke / per stroke |
| `CYCLE_RATE_WINDOW_US` / `CYCLE_OPEN_RATE_RPM_S` = `CYCLE_CLOSE_RATE_RPM_S` / `CYCLE_MIN_RISE_RPM` + `CYCLE_MIN_RISE_FRACTION` | 150 ms / 25 / 15 rpm + 10 % | slope hysteresis flipping the phases; no phase minimums any more. The rise is measured from the lowest filtered rpm of the spell, seeded from its first reading that sees a turning wheel |
| `CURVE_MIN_INTERVAL_MS` | 25 | throttle on the stream sample taken between phase boundaries, in either phase: a 16 magnet wheel at 150 rpm sends an edge every 25 ms |
| schema ranges | speed 1–3, deceleration 0–1, magnets 1–64 | |

---

## 11. Measured on the machine

Build `2026-11-19 18:09Z`, `magnets: 4`, raw per-pulse stream (§8). Three hand-spun coasts:
105 → 8 rpm in 15.8 s, 202 → 7.5 in 19.6 s, 198 → 7.9 in 19.5 s. Fitted over the 151 slope
points they give (`v` = deceleration in rpm/s):

| law | coefficients | R² |
|---|---|---|
| `v = a·ω` — the shape `calc_log_rate` assumes | a = 0.257 /s | 0.54 |
| `v = b·ω²` — the shape the power formula assumes | b = 2.14e-3 | 0.67 |
| `v = a·ω + b·ω²` | a = 3.1e-2, b = 1.91e-3 | 0.67 |
| `+ c₀` bearing/wall | c₀ = 1.30 | 0.67 |
| single exponent, log-log | **n ≈ 1.3** | — |

- Below about 110 rpm the coast is clean exponential (that run alone R² 0.98) — there the torque
  really is proportional to ω. Above it the exponent climbs; neither ω nor ω² covers the whole
  coast, and the two-body form of §5.3 fits *worse*, so the missing structure is not the water
  vortex. The likely culprits are the 21 % wetted arc and surface splash (§5.1).
- Consequence for the reported `drag`, from the fitted law: the log-rate `|λ| = v/ω` at
  50 / 100 / 150 / 200 / 250 rpm corresponds to 127 / 222 / 318 / 413 / 509 in sensor units. The
  drag factor is a property of the effort, not of the machine — §6(a) measured rather than argued.
- The 2-minute piece (59 strokes, 15.7–17.4 spm, 1.02–1.20 s drive, ≈127 W peak): the rpm at the
  end of each release — the swirl proxy — rose 87 → 102 (+17 %), and the reported `drag` rose
  254 → 301 (+18 %) over the same stretch. Swirl spin-up (§6c) and effort tracking (§6a) are both
  visible; their shares are still not separated.
- Still missing: the device's own DEBUG log (per-release drag values, clamp warnings). The
  recorder's log handler did not match this aioesphomeapi packet shape and captured nothing.

Next: E3 (known-mass drop) pins `I_p`; only then do `a` and `b` become torques.

## 12. Swirl test and a steady piece (same evening, after fixing the log capture)

The tank is sealed, so the swirl cannot be imposed by hand. It is imposed by the machine:
coast immediately after a 2-minute piece (water at maximum swirl, surface churning) versus
coast after 3-5 minutes of stillness. Deceleration measured from the raw stream, at equal rpm:

| rpm | calm | calm | calm | **post-row swirl** | after pull |
|-----|------|------|------|--------------------|------------|
| 160 | 63.2 | 59.2 | 61.5 | **64.1** | 59.7 |
| 120 | 34.2 | 32.0 | 31.6 | **33.2** | 31.3 |
| 80  | 13.1 | 13.0 | 13.1 | **13.3** | 13.1 |
| 40  | 5.0  | 4.5  | 4.7  | n/a     | 4.8 |

rpm per second, five coasts, sessions 80 minutes apart. At 80 rpm the spread is 1 %; at 160 rpm
it is 4 %. **A tank of water that is already turning drags the wheel down exactly as hard as the
same water at rest.** The two-body / whole-tank vortex model in §5 does not explain coast-down and
should not be used for it; it survives only as a bound on how much energy the water can hold.
Deceleration is strongly rpm-dependent, exponent 1.5 at low rpm rising past 2 near 160 rpm —
consistent with the mixed `a*omega + b*omega^2` law of §11 plus extra loss at high rpm
(splash: the sealed chamber lets a blade pile water up in front of it).

The 2-minute piece: 34 strokes, 17.1-18.1 strokes/min, peak rpm climbing 195 to 213-220 over the
first ten strokes then flat, release-end rpm steady at 102-108, release length 2.4-2.6 s. The
firmware's drag reading stayed 264-297 over the whole piece, +/- 6 %. In the earlier piece the same
reading drifted 254 to 301 while the stroke rate climbed. So the drag reading is a faithful proxy
for how hard the stroke was, and the earlier drift was the rower, not the machine.

The deceleration clamp is active during every release. The log shows 108 warnings in this session,
for example `rpm 105.6 below drag floor 106.6, clamping`. The stream carries the raw value so the
measurements above are clean, but the speed and power the firmware reports during a release are
lifted by the clamp. The on-device clamp A/B while rowing is now closed (the closed item earlier in this
file): with the floor on, the published stroke rate lands within a few percent of the rowed cadence; the
stroke-counting envelope that A/B settled is set out below.

### Five coasts end to end (2026-11-23 capture)

One logging session, five coasts started by hand and run down until the wheel sat still: 289 → 3.0 rpm in
20.6 s, 277 → 2.7 in 21.6 s, 306 → 6.0 in 20.8 s, 228 → 5.4 in 19.1 s, 222 → 4.9 in 20.9 s. Deceleration is
fitted from the raw edge widths — 8718 edges in the capture — with 16 edges per fit, one full turn of the
magnet ring, because 7-edge fits pick up the magnet spacing jitter above about 120 rpm. Pooled medians per
rpm band:

| rpm | 12.5 | 25 | 37.5 | 50 | 62.5 | 75 | 100 | 150 | 200 | 250 |
|-----|------|----|------|----|------|----|-----|-----|-----|-----|
| rpm/s | 3.3 | 3.7 | 4.4 | 5.5 | 8.3 | 11.6 | 23.3 | 49.5 | 82.2 | 150 |
| samples | 258 | 675 | 855 | 882 | 756 | 651 | 438 | 291 | 233 | 97 |

- 12.5-37.5 rpm is a plateau: 3.3-4.4 rpm/s, and the wheel is still on it in the last edges before it stops.
  That is close to a constant torque, not one proportional to rpm. At 20 rpm it is 1.30 × 3.7 × 0.105 ≈
  0.50 N m, half the `parasitic_torque` default of 1.00, and below the 0.64-0.75 N m that
  `parasitic-load-dependence.md` measured at the same speed. Both figures are free-wheel numbers, and a
  pull meets 1.7-2.3 N m (§14), so `parasitic_torque` may be covering work a coast never shows. It is left
  at 1.00 and this gap is recorded as open.
- Above ~240 rpm the coasts are only a few edges deep and the fit is noisy (97 samples at 250 rpm spread
  144-166 rpm/s), so nothing above 250 rpm is claimed; the 312.5 entry is an extrapolation. The per-entry
  spreads are in `drag-table-fit.md` in the rowing-machine spec folder.
- The table keeps 6.5 at 50 rpm and 9.2 at 62.5 although this fit says 5.5 and 8.3: the recorded rig sessions
  in the tests are pinned to captures taken with those entries, and re-pinning them is a separate call.

### 12.1 Where stroke counting is trustworthy (2026-11-23 margins)

A drive is only counted as a stroke if it lifts the wheel by at least `max(15 rpm, 0.10 × the lowest
filtered rpm before it)`. Measuring that margin (`rise / required`) on every drive of each capture we
hold with a known pull count, read straight off the component's own peak/trough:

| session (clamp ON unless noted) | pulls | strokes credited | trough rpm | peak rpm | worst margin ratio |
|---|---|---|---|---|---|
| 20-pull | 20 | 20 | 3–147 | 193–253 | 3.05 |
| block3 20-pull | 20 | 20 | 23–144 | 161–243 | 1.09 |
| abA | 20 | 20 | 36–152 | 165–247 | 1.07 |

Counting is **high-certainty while the wheel trough between strokes stays below about 150 rpm** — the
band every normal, average-power session lives in (~17–19 strokes/min, troughs under ~150 rpm). There the
flat 15 rpm floor governs, real pulls rise 16–134 rpm, and every recorded session counted its full pull
count. The tightest real pulls still cleared by ~7 % (rise ~16 rpm at a ~147 rpm trough), so the headroom
there is real but thin. Above a ~165 rpm trough the `10 %` floor takes over and a drive must lift a wheel
that is already spinning fast; full pulls that cannot are dropped. That only happens at all-out sprint
speed or with the deceleration floor off — a known, accepted limitation; see `merge-defect-2026-11-23.md`.

## 13. The drive side is not free (luggage-scale probe, pulley attempt)

1.5 kg on a luggage scale at the handle is needed to move it at all: 14.7 N, 0.88 N*m referred to
the 0.060 m drum. That is the return band plus the cord path. It does **not** act on the flywheel
during a coast — the freewheel decouples the handle side — which is why coast-down came out clean.
It does mean every drive stroke pays that toll first.

2 kg hanging over a metal pipe as a pulley moved nothing: rope on pipe is a capstan, about 90 deg of
wrap at µ ≈ 0.3 costs a factor of e^1.5 ≈ 4.5, so 19.6 N arrives as roughly 4 N, under the 14.7 N
breakaway. A bearing sheave (skate/rollerblade wheel on a bolt) or no change of direction at all is
required for a mass-drop test.

Pulley-free alternative that gives the same number: pull the handle at a *steady* speed with the
scale in line, at two different speeds, and subtract. The band and cord friction are the same in both
pulls, so the difference in tension is pure flywheel drag:
`I_p = (T1 - T2) * r_s / ((a*w1 + b*w1^2) - (a*w2 + b*w2^2))`, with `a`, `b` from §11 and the rpm
read from the live stream rather than guessed.

## 14. First absolute numbers: luggage-scale drags

> Superseded for `I_p` and `tau_para` by §16: a 5.1 kg mass over a bearing sheave holds a known
> tension, a luggage scale does not. The coast law `D(omega)` of §11-§12 is untouched.

Method: drag the handle with a luggage scale in line, at two paces, one continuous pull each. The
stream gives rpm and its slope, so each pull is one equation
`T * r_s = I_p * (D(omega) + d omega/dt) + tau_para`, with `D` the coast law of §11. Six pulls,
two paces, one least-squares solve — the band and cord friction come out as their own term instead
of being guessed.

| pull | scale | mean rpm | coast drag rpm/s | measured slope rpm/s | torque N*m |
|------|-------|----------|------------------|----------------------|------------|
| slow 1 | 2.7 kg | 34.7 | 3.8 | +2.7 | 1.59 |
| slow 2 | 3.9 kg | 39.7 | 4.6 | +6.4 | 2.30 |
| slow 3 | 3.4 kg | 34.5 | 3.8 | +5.1 | 2.00 |
| fast 1 | 12.4 kg | 85.9 | 15.4 | +47.2 | 7.30 |
| fast 2 | 13.8 kg | 107.5 | 25.3 | +29.7 | 8.12 |
| fast 3 | 13.4 kg | 95.8 | 19.6 | +35.9 | 7.89 |

    I_p       = 1.12 kg m^2      (0.95 - 1.35 if the measured slopes are off by 25 %)
    tau_para  = 0.98 N m         = 1.5 kg at the handle, which is the breakaway force measured
                                  with the scale, an independent check that lands on the same number

Then the drag coefficient that §11 could only give as a ratio becomes absolute:
`c = I_p * alpha / omega^2 = 1.12 * 3.39 / 12.57^2 = 0.024 kg m^2` at 120 rpm. The geometric
wetted-arc estimate of §11 was 0.02 - 0.07 kg m^2. Two independent routes, agreeing at the low end
of the geometric band.

`I_p` of 1.12 kg m^2 is far more than the wheel, shaft, magnets and drum can weigh, so most of it is
**hydrodynamic added mass**: the chamber is sealed and the water is shallow, so every blade has to
push water out of its way through a narrow gap, and that water behaves like extra inertia glued to
the blade. This fits §12 rather than contradicting it: added mass is not circulation, so a tank that
is already turning stores nothing extra and coast-down is unchanged.

Releases during rowing are clean coasts. Raw deceleration inside the 2-minute piece at 170 / 140 /
110 rpm was 59.8 / 44.3 / 28.2 rpm per second, and the free coast right after the same piece
60.4 / 44.7 / 27.9. The cord, band and handle put no load on the flywheel once the stroke has ended.
The firmware disagrees with itself, though: over those same releases it reported a drag value of
about 287 where the raw stream gives about 358, because its own rpm is lifted by the deceleration
clamp. During strokes its drag number reads roughly 20 % low.

Three middle-pace drags more (12.7, 11.5, 11.7 kg at 83-91 rpm) makes nine equations in two
unknowns:

    I_p       = 1.14 kg m^2   ->  1.1 +/- 0.2
    tau_para  = 1.07 N m      ->  1.0 +/- 0.1   (breakaway said 0.88)
    residual  = 0.55 N m      =  0.9 kg at the handle, which is the scale's own reading error

The model's predicted handle force per pull comes out 14.6 / 13.0 / 13.1 / 12.4 / 11.4 / 10.2 kg
against the scale's 12.4 / 13.8 / 13.4 / 12.7 / 11.5 / 11.7 kg.

With `I_p`, `tau_para`, `D(omega)` and `r_s` all measured, handle force during a drive phase is no
longer a guess: `F = (I_p * (d omega/dt + D(omega)) + tau_para) / r_s`, and this same scale test is
the validation for it.

## 15. Handle force in newtons (implemented)

While the cord is engaged the handle force is fully determined by what the flywheel does:

    F = ( I_p * ( d omega/dt + D(omega) ) + tau_para ) / r_s        [newtons, omega in rad/s]

`D(omega)` is the coast-down law of §11-§12 and it is *added*, because during a drive the rower pays
that torque as well as accelerating the wheel. Computed from raw rpm only (`raw_rpm_` in the
firmware): the deceleration clamp lifts the reported rpm and would corrupt both the rate and the
table lookup. The rate is raw rpm against the newest stored pulse at least 700 ms old
(`FORCE_RATE_WINDOW_US`, see the guard below), over the real elapsed microseconds, with nothing
smoothed in front of the differentiation: an exponential average there scales the acceleration by (1 - e^(-t/tau)) measured
from wherever that average last restarted, and the catch - where the force peaks - is the start of
that window. A quarter of a turn at four magnets is 100-400 ms through a stroke, so the window spans
two to seven pulses of the stroke's own acceleration rather than one pulse's noise.

| constant | yaml key | default | range | where it comes from |
|---|---|---|---|---|
| `I_p` | `inertia` | 1.30 kg m^2 | 0.1-5 | §16: the rig's figure, +/- 0.05; as a test the six pulls resolve +/- 0.1 (§14's scale gave 1.1) |
| `tau_para` | `parasitic_torque` | 1.00 N m | 0-5 | §14, +/- 0.1; the breakaway pull of §13 said 0.88 |
| `r_s` | `drum_radius` | 0.0575 m | 0.01-0.2 | §1 H9 |
| - | `drag_scale` | 1.0 | 0-3 | tuning knob over the whole table |

Coast-down `D`, rpm per second, one entry every 12.5 rpm from 0 to 312.5 (`DRAG_TABLE_RPM_PER_S`,
interpolated piecewise linearly and clamped to the span):

    0.0, 3.3, 3.7, 4.4, 6.5, 9.2, 11.9, 16.8, 21.6, 28.6, 35.5, 44.4, 53.3, 61.6, 70.0, 77.5,
    85.0, 92.9, 100.8, 109.2, 117.5, 126.2, 134.9, 143.9, 153.0, 162.0

A fit is not enough here: the measured curve is steeper above 150 rpm than any quadratic that also
fits the low end. 12.5-250 rpm is measured on the machine (§12); above 250 rpm the entries are
interpolated or extrapolated, and the half-step entries between 50 and 300 are straight midpoints of
the old curve rather than new measurements.

The nine drags of §14, recomputed from the firmware's constants as they were then (the matching test
was retired by §16, which showed the scale to be the weaker instrument):

| mean rpm | slope rpm/s | scale N | firmware N | error |
|---|---|---|---|---|
| 34.7 | +2.7 | 26.5 | 29.4 | +10.9 % |
| 39.7 | +6.4 | 38.3 | 38.1 | -0.5 % |
| 34.5 | +5.1 | 33.4 | 33.9 | +1.6 % |
| 85.9 | +47.2 | 121.6 | 138.3 | +13.7 % |
| 107.5 | +29.7 | 135.4 | 123.2 | -9.0 % |
| 95.8 | +35.9 | 131.5 | 123.9 | -5.8 % |
| 91.4 | +34.3 | 124.6 | 117.6 | -5.6 % |
| 82.6 | +33.0 | 112.8 | 108.5 | -3.8 % |
| 85.4 | +26.1 | 114.8 | 97.4 | -15.2 % |

All nine inside +/- 20 %: mean signed error -1.5 %, mean absolute 7.3 %, which is the size of the
scale's own reading error (§14). Against the §16 inertia the same nine come out +11.6 % high on
average (-2.4 % to +31.9 %): the agreement above was between the firmware and the scale's own
calibration, and a mass on a cord has no calibration.

The same check through the firmware's own pulse path, not just the formula
(`RowingForce.ARampUpHoldsItsForceFromTheFirstPulse`): a four-magnet wheel taken from 55 to 126 rpm
at 45 rpm/s, every pulse compared with what the fit predicts at that rpm. Its first reading, 272 ms
into the drive at 65.3 rpm, reads 121.9 N where the fit says 121.9 N; the smoothed rpm read 35.5 N
there, and did not reach 90 % of the figure anywhere in that ramp.

Two more facts settled the rate's sampling. Taking it across two consecutive pulses divides a speed
change that took the *previous*, longer pulse period by the new shorter one - an over-read of
(T_prev + T_now) / (2 T_now) - and on the machine a single missed edge in the middle of a drive did
exactly that: the stroke peak went from 430 N to 3945 N, which is the four times the luggage scale
that `kraft` was showing. So the rate is taken against the newest stored pulse at least
`FORCE_RATE_WINDOW_US` old, over the real elapsed microseconds, and the peak the `kraft` entity
reports is the largest reading of the drive, not the one that closed it. Measured after that change:
the same missed edge leaves the peak at 360 N unchanged
(`RowingForce.OneMissedEdgeDoesNotMoveTheStrokePeak`).

The window was 300 ms until §16. The pulley pulls turn a 45 rpm wheel, which at four magnets is a
pulse every 300-460 ms, so a 300 ms baseline had one pulse under it and the six pulls scattered 38-71 %
sample to sample against a pull that never changes. At 700 ms the baseline is two to three pulses, the
scatter falls to 9-27 % and every pull's mean lands within 8 % of the mass (§16). The ring holds 16
pulses and the widest span it can offer is 15 gaps, so it reaches 700 ms back down to a 46.7 ms
period, about 321 rpm at four magnets and 80 rpm at sixteen; above that the reference is the oldest pulse in the ring.

The same recording forced one guard. A pulse's rpm is the mean over the interval that produced it, so
subtracting a reference rpm is only honest across a span as wide as that interval: at the catch the
newest pulse old enough is the long quiet tail before the pull, and the whole of the cord taking up
its slack lands in the numerator. Two of the six pulls started from a wheel that had stood still for
minutes, and their catch read 151.8 N and 164.3 N - three times what 5.1 kg can hold. Each ring entry
therefore carries the interval its rpm was measured over, and if that interval is more than a quarter
wider than the span the rate is taken across, there is no rate and there are no newtons. A span equal
to the interval is the honest difference of two adjacent intervals, so the ceiling carries that much
slack rather than sitting on exact equality. The interval has to be stored
rather than inferred from the neighbouring edge, because the window is also refilling after every
stop, and above 321 rpm it never holds a pulse 700 ms old at all: the oldest entry there is then the
reference, with no neighbour in the ring to infer from (`RowingForce.AWindowStillRefillingMeasuresNoNewtons`).

A third rule rides on the sign of the ring entry's rpm: a reading the deceleration floor lifted was
itself impossible as a *speed* - a missed flywheel edge reads a five-times-slowed wheel - and such an
entry may never be the subtraction's reference when the scan finds one that is old enough, because
subtracting from an artefact invents acceleration the wheel never had.
(`RowingForce.OneMissedEdgeDoesNotMoveTheStrokePeak`: the pulse after a miss lands on the pre-miss
reference instead of the artefact, and the stroke peak does not notice the miss.)

In the fallback - the oldest stored pulse, which is the only reference there is once sixteen pulses
span less than 700 ms, above ~321 rpm at four magnets and above ~140 rpm at sixteen - that refusal
went too far, and it was separated out on 2026-11-24 (`CPP-FORCERING-001`). The flag says the speed
the clamp substituted was fiction; the pulse still happened and the ring still holds its raw reading
and the interval it was measured over. Refusing the entry outright meant that at the shipped floor a
median 52 % of a drive's pulses got no rate, no newton and no work, while still sitting in the
denominator: published `zugleistung` read 0.43× a force-model-free reference where the same estimator
with an un-flagged reference reads 0.94-0.97×
(`specs/rowing-machine/zugleistung-clamp-invariance.md`). So the fallback now subtracts the raw
reading the ring already holds, and the interval ceiling above is what decides whether that reading
is too coarse. The scan still steps past a flagged entry, and `sizeof(RpmEdge)` is still 12 bytes.

The hazard that came with it - a missed edge carries the same flag, so the fallback can now lean on
one - was measured, not assumed. The device logs the raw rpm and the floor it fell under for every
clamp firing, so the two kinds are separable by that ratio, and in the A/B capture none of the 496
drive pulses whose reference was a flagged fallback was missed-edge-shaped: all 2011 firings were
close calls, the worst reading 84 % of its floor and the median 95 % of it. In the two rig blocks,
where 38/220 and 33/349 firings *are* missed-edge-shaped, a flagged fallback is the reference for 0
and 31 drive pulses, so one pulse in the whole capture subtracts
across a missed edge, and its newton (113 N against the 98 N the mass holds) is inside the force bias
that block already carries (§14/§16). Re-measure the ratio before adding any further guard, and
`RowingForce.TheFloorDoesNotChooseWhichPulsesEarnANewton` pins the landed rule: sixteen magnets at
250 rpm with a floor-lifted wobble every fourth pulse, and every pulse both the floored and the
floorless machine calls a drive must read the same newtons.

0.0 in `"F"` and in `kraft` means there was no honest rate for that pulse, not that the pull let go.
A drive whose pulses are all guarded publishes 0.0 N, and a curve that dips to 0 in the middle of a
pull says the flywheel was measured against something too old to subtract.

The sparse catch - 5 rpm crawling, a first gap of 573 ms, 74 rpm/s up to 185 rpm
(`RowingForce.ASparseCatchDoesNotInventANewtonPeak`) - is the worst case for both rules: its peak
reads 363 N against the 392 N the fit gives at that rpm. The first six readings sit outside a 15 %
band, three of them diluted by the three seconds of crawl behind them and two more over-read because
their reference rpm is itself a 572 ms mean. From a 125 ms gap onwards every reading is within 4 %.

The figure reaches the stream as `"F"` (one decimal, unsmoothed, 0.0 whenever the phase is not a
drive). The `force` sensor publishes the largest reading of the drive that just ended rather than
the reading of the pulse that ended it - by that pulse the pull is over and the number is a brake.

Handle power is that same force times the cord speed, `v_c = r_s · 2π rpm/60`. The firmware sums
`F · v_c · Δt` over the drive phase in progress - a rectangle per pulse, because the force and the
rpm are both means over the interval that produced them - and `handle_power` publishes that joule
total divided by the drive's own length. It is a mean over the drive, not the watts at the pulse
that closed it, and the pulses the guard found no rate for sit in the denominator as zero work.
The deceleration clamp no longer reaches that numerator: since `CPP-FORCERING-001` the fallback
reference is the raw reading of the oldest stored pulse even when the floor lifted that pulse, so
which pulses earn a newton is the same with the floor on and off (measured on the A/B capture: the
share of drive pulses earning none fell from a median 52 % to ~1 %, and run A's joule total from
0.43× to 0.94× a force-model-free reference, 0.97× at drive peaks of 200-250 rpm). What is still
clamp-fed is the window itself: the phase machine rides the clamped and filtered trend, so which
pulses are summed and what the drive's own `close_ms - drive_in_ms_` denominator is both move with
`max_deceleration` - worth 0.78-1.03× of the watts at matched drives, against the factor 2.3 the
numerator used to be (`specs/rowing-machine/zugleistung-clamp-invariance.md`).

That was the second, independent witness against the `k · v³` watts, since deleted with its constant:
the cube law is what the flywheel pays the
water, `F · v_c` is what the hand puts in. They part company through a drive, where the wheel is
being spun up, and should close up as a whole-stroke average. `handle_power` sitting persistently
*above* the cube-law watts at the same rpm said `I_p` or `tau_para` is too high, or the coast table
too steep; persistently *below* said the force is under-read or the cord is slipping. On the pulley
rig of §16 the anchor is 49.7 N at 49-52 rpm, a cord at 0.31 m/s, so 15.6 W at the wheel's fastest
pulse; over a whole drive the six-pull replay prints 7.8-10.1 W, the difference being the slow start
and the guarded pulses of §15.

## 16. The pulley rig: an absolute pull

A 5.1 kg mass on a cord over a bearing sheave, tied to the handle, pulled the wheel six times:
0.85-0.94 m of cord in 2.5-3.1 s, the wheel reaching 49-52 rpm. The mass's own acceleration stayed
under 0.1 m/s^2 over that stretch, so the tension it held was m(g - a) = 49.5-49.9 N the whole way
through the pull, and no steady force above m*g = 50.0 N plus a little sheave friction can reach the
handle. No operator holding a scale inline, no reading error: this is the drive-side instrument §13
could only reach for.

    I_p = 1.23 - 1.26 kg m^2   least squares against 49.7 N over 34-35 pulling pulses, taken at
                               differentiation baselines of 500-900 ms
        = 1.30 +/- 0.05 kg m^2   the rig's own figure - the mass and the drop are known to better
                                 than that, whatever the recording resolves - and the firmware
                                 default now

The default sits above the fit, not on it: the fit inherits the recording's one-decimal rpm and the
pulses where the cord took up its slack, and it moves from 1.23 to 1.26 just by changing the
differentiation baseline. The six pulls as a test resolve `I_p` to about +-0.1, not to the rig's
+-0.05: at 1.20 two pulls fall out of the +-10 % band and at 1.40 all six still pass. §14's 1.1 came
from the scale, and beside a mass the scale reads about 12 % light (§15). `tau_para` is untouched: a
near-constant pull mostly pays drag and the parasitic torque, and both are already pinned
independently by the coasts of §11-§12 and the breakaway pull of §13.

What the mass cannot do is drive the wheel faster than (m g r_s - tau_para) / I_p = 1.54 rad/s^2 =
14.7 rpm/s. Pulses that read a steeper rise than that are the cord snapping taut after taking up its
slack: a real impulse, which can pass m*g for one pulse, which is why the guard of §15 does not
remove it, and why the worst samples of the six pulls stop at 48.5-70.4 N instead of at 50.

Replaying the recorded pulses through the component, the same pulses both times, over the samples
where the mass was still pulling. The clock is driven from the interval each recorded rpm was measured
over, `60 / (rpm x magnets)`, because that is the interval the component stamps its edge with and
differentiates across; the stream's own `gap` field is a second, millisecond clock that disagrees with
it on 41 % of the samples above 5 rpm, and a replay clocked from `gap` reproduces the newtons the
machine published for its own samples to about 5 % median instead of about 1 %.

| baseline | means per pull | worst sample | sample scatter |
|---|---|---|---|
| 300 ms, `I_p` 1.10, no guard (as recorded) | 54.2-64.3 N | 96-158 N | 38-71 % |
| 700 ms, `I_p` 1.30, guard (this commit) | 46.4-52.1 N | 54-70 N | 9-27 % |

The first row is what the machine published that evening: its own stream carries 151.8 N, 164.3 N,
93.0 N, 87.8 N, 67.9 N and 60.6 N as the first force of those six pulls, on a rig that cannot hold
50.0 N steadily. Two of the pulls started from a wheel that had stood still for minutes.

`RowingForce.ThePulleyRigsSixPullsReadItsKnownForce` holds all six pulse streams, names the pulse
that carried each of those six artefacts and asserts it now reports no newtons: the means print as
45.9-52.2 N, the pooled figure is 48.9 N over 29 samples, and the worst peak `kraft` would publish is
70.4 N. Ten of the rising samples are guarded, six of them the artefacts above.
