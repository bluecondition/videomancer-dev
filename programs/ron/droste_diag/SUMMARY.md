# Droste Diag — a gentler Drift speed curve (A/B copy of Droste 1.0.0)

**Status: v1.1.0 built 2026-12-26, waiting for Ron's hardware comparison against Droste.** Droste
(`programs/ron/hardline/droste`, released 1.0.0) is unchanged.

## Why

A user report on the released Droste: with Glide off and an LFO on Drift, a square wave behaves, but a saw
"is a bouncing ball" that "takes time to get up to full modulation", and a triangle "does not reach the
full extents" unless the LFO is very slow.

Nothing eases the knob with Glide off. Two things in the design give the report:

1. Drift is a speed. The picture shows the running total of it (one accumulator, stepped per field), so a
   sawtooth speed gives arcs with an instant reversal: a bouncing ball.
2. Droste's speed curve is 8 octaves on each side of the centre. The speed halves every 12 % of the knob:
   50 % of the knob is 5.5 % of the top speed. A saw or triangle touches the fast part only for a few
   fields.

This copy changes the second. The first is what the control is, and stays.

## What changed

Only the K5 decode in the per-field sequencer (states 35 .. 53 of `p_frame`):

| | Droste 1.0.0 | Droste Diag 1.1.0 |
|---|---|---|
| Curve | 2^-12 x 2^x copy per field, x = 0 .. 8 octaves | 2^-8 x (2^x - 1) copy per field, x = 0 .. 4 octaves |
| Just past the dead zone | 0.015 copies/s (a jump from still) | starts at 0 and rises evenly |
| 25 % | 0.05 copies/s (1.3 % of top) | 0.18 copies/s (5.4 %) |
| 50 % | 0.20 copies/s (5.5 %) | 0.63 copies/s (18 %) |
| 76 % | 0.91 copies/s (25 %) | 1.58 copies/s (47 %) |
| 100 % | 3.63 copies/s | 3.40 copies/s |
| Half the top speed at | 88 % | 77 % |
| Saw / triangle LFO, full depth: mean speed against a square wave | 17 % | 28 % |
| 2 Hz saw: fields per cycle at half top speed or more | 3 of 30 | 7 of 30 |

(60 fields a second. Dead zone unchanged: centre +-24 counts = +-4.7 %.)

In the code: the octave count is `u/2 + u/64 + u/128` (was `u + u/32 + u/64`), the shift is 4 + octave (was
the octave), and after the shifts 2^-8 copy per field is taken off (the top four bits of `s_spd(23 downto
8)` minus 1), so the curve starts at zero. Checked over all 1024 knob values in an integer model at the
RTL's widths: monotonic, no wrap, largest step between neighbouring knob values 1155 / 2^20 copy per field
(Droste: 1315).

## Same speeds, new knob positions

The default and the two presets that set Drift were moved so they run at the speeds they have in Droste:

| | Droste | Droste Diag |
|---|---|---|
| Default | 680 (+33 %) | 586 (+14 %) |
| Round Whirl | 760 (+48 %) | 642 (+25 %) |
| Tight Frames | 600 (+17 %) | 558 (+9 %) |

**The cost:** the slow speeds now sit in less of the knob. The range from still to the default speed is
+5 % .. +14 % (was +5 % .. +33 %), in steps of about 22 / 2^20 copy per field per knob count.

Everything else (controls, labels, the other presets, latency 44) is Droste 1.0.0.

## Build

Stock LZX build (`./build_programs.sh ron droste_diag`, router1), `[firmware] seed = 44` (Droste's seed,
kept), 2026-12-26. All 8 configs pass; vmprog `out/rev_b/ron/droste_diag.vmprog`.

| Config | Fmax (post-route) | LC | Block RAM |
|---|---|---|---|
| HD Analog | 84.78 MHz | 6,702 | 15 |
| SD Analog | 79.21 MHz | 6,884 | 16 |
| HD HDMI | 86.56 MHz | 6,704 | 15 |
| SD HDMI | 88.24 MHz | 6,749 | 16 |
| HD Dual | 86.51 MHz | 6,843 | 16 |
| SD Dual | 84.91 MHz | 7,034 | 19 |
| HD Standalone | 83.08 MHz | 6,813 | 15 |
| SD Standalone | 81.63 MHz | 6,965 | 18 |

HD needs 74.25 MHz, SD 27 MHz. SD Standalone took 410 s where the others took about 80 s: the time fits one
300-s kill on seed 44 and a route on the stock fallback seed 45 (the builder deletes its logs, so the seed
is read from the time, not from a log line).

Not simulated: the change is per-field arithmetic, checked in the integer model above. The HD HDMI encoder
timing was not read for this placement; Droste draws neutral chroma only (U = V = 512), which a Cb/Cr line
swap cannot change.

## If Ron approves

Copy the K5 decode (states 35 .. 53), the `s_gl` start value and the three Drift values in the TOML into
`programs/ron/hardline/droste`, and update its README / SUMMARY (K5 row, the Motion section's speed
range and default). Astroid, Blaze, Holofoil and Whorl carry the same 8-octave decode.
