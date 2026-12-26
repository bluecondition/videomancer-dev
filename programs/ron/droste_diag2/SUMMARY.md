# Droste Diag 2 — Drift becomes a loopable Zoom position (A/B copy of Droste 1.0.0)

**Status: v1.2.0, 2026-12-26, waiting for Ron's hardware comparison.** Droste
(`programs/ron/hardline/droste`, released 1.0.0) and `droste_diag` (the gentler speed curve) are unchanged.

## Why

Ron, 2026-12-26: "a diag version where the Drift control is a position/zoom control that would be modulatable
and loopable by using wave forms ... the internal VM waveforms of modulation I mean, you would just make the
extents of it loopable".

It follows a user report on Droste: Drift is a speed, so a saw LFO on it moves the picture like a bouncing
ball. With K5 as a position, the picture does what the waveform does.

## What K5 does

K5 is named **Zoom**, -100 .. +100 %, default 0 %. It sets where the picture stands on its endless zoom. Up =
zoom in (frames flow out of the centre).

**100 % is exactly one copy**, and one copy further in is the same picture. So -100 %, 0 % and +100 % look
identical, and the travel closes on itself:

| Modulation on K5 (knob at 0 %) | What the picture does |
|---|---|
| Saw, full depth | endless zoom at a steady speed, 2 copies a cycle, no seam at the jump |
| Saw, half depth | the same, 1 copy a cycle |
| Saw, other depths | zooms, then jumps back at the end of each cycle |
| Triangle or sine | zooms in and out, any depth |
| Square, full or half depth | **nothing visible**: both ends are the same picture |
| Square, a quarter or three quarters | flips between two positions half a copy apart |

- With no modulation the picture stands still (Droste zoomed by itself). The camera and Osc still move it.
- The loop closes by whole copies whatever Period, Arms, Twist, Motif or Frame are set to.
- If the knob is off 0 % at full depth, the firmware clips the wave at one end: the zoom pauses there, then
  goes on.

## Glide

Every difference is taken the short way round the loop, so the saw's jump from +100 to -100 is one count
forward. Glide On does not rewind through the picture; it trails a steady loop a little and keeps its shape.
It also smooths very slow loops between knob counts. It does shrink a fast triangle (0.5 Hz: 1.3 of 2 copies),
as on any knob. Glide Off has no easing.

## In the code

Only the K5 path of the per-field sequencer (`p_frame`, states 35 .. 44) differs:

- 512 knob counts = one copy, so the position is the knob's low 9 bits and all arithmetic wraps by itself.
- State 36: a +-1-count hold against pot jitter that trails a moving knob by one count, so slow sweeps move in
  single counts (1/512 copy).
- States 37 .. 39: Glide gathers the moves in a 24-bit "still to go" (+-8 copies) and releases 1/16 a field.
  A plain ease on the wrapped position would slip backwards once a loop ran faster than about 1 Hz.
- The 8-octave speed decode and the speed accumulator are gone.

Checked in an integer model at the RTL's widths, saw 0.02 .. 12 Hz, Glide on and off: 2.000 copies a cycle, the
step per field never off by more than one count, no overflow.

TOML: K5 renamed, default 512; Round Whirl and Tight Frames no longer set K5. Latency 44, as Droste.

## Build

Stock LZX build (`./build_programs.sh ron droste_diag2`, router1), `[firmware] seed = 44` (Droste's seed,
kept), 2026-12-26. All 8 configs pass; vmprog `out/rev_b/ron/droste_diag2.vmprog`.

| Config | Fmax (post-route) | LC | Block RAM |
|---|---|---|---|
| HD Analog | 89.65 MHz | 6,716 | 15 |
| SD Analog | 89.03 MHz | 6,776 | 16 |
| HD HDMI | 88.43 MHz | 6,709 | 15 |
| SD HDMI | 83.96 MHz | 6,672 | 16 |
| HD Dual | 88.34 MHz | 6,784 | 16 |
| SD Dual | 88.79 MHz | 6,940 | 19 |
| HD Standalone | 86.11 MHz | 6,739 | 15 |
| SD Standalone | 83.18 MHz | 6,861 | 18 |

HD needs 74.25 MHz, SD 27 MHz. Not simulated.
