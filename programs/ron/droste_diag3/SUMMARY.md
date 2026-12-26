# Droste Diag 3 — a Curve / Linear switch for Drift (A/B copy of Droste 1.0.0)

**Status: v1.3.0, 2026-12-26, waiting for Ron's hardware comparison.** Droste
(`programs/ron/hardline/droste`, released 1.0.0), `droste_diag` (gentler curve) and `droste_diag2` (Zoom
position) are unchanged.

## Why

Asked for on 2026-12-26: "have you tried a purely linear speed response, with no curve at all? Yes, there would
be less control at low speeds, but maybe that's OK. For the fast moving stuff I'm doing, it might be fine ...
maybe a different parameter could be sacrificed to enable a response curve control. E.g. a toggle switch to
enable the curve, like the toggle to enable Glide."

## What changed

**S10 is Response: Curve / Linear** (default Curve).

- **Curve** is the released Drift, bit for bit. The default and the presets that set Drift run as in Droste.
- **Linear** makes the speed proportional to the knob, from still at the edge of the centre dead zone (+-24
  counts = +-4.7 %, unchanged) to the same top speed.

| Drift | Curve (released) | Gentler curve (`droste_diag`) | Linear |
|---|---|---|---|
| 10 % | 0.02 copies/s | 0.04 | 0.20 |
| 25 % | 0.05 (1.3 % of top) | 0.18 (5 %) | 0.77 (21 %) |
| 50 % | 0.20 (5.5 %) | 0.63 (18 %) | 1.73 (48 %) |
| 76 % | 0.91 (25 %) | 1.58 (47 %) | 2.72 (75 %) |
| 100 % | 3.63 | 3.40 | 3.62 |
| Saw / triangle LFO, full depth: mean speed against a square | 17 % | 28 % | 48 % |
| 2 Hz saw: fields per cycle at half top speed or more, of 30 | 3 | 7 | 15 |

(60 fields a second, integer model at the RTL's widths.)

**The cost of Linear:** one knob count is 0.0074 copies/s. The released default speed (0.075 copies/s) sits at
+7 %, ten counts past the dead zone. Flipping to Linear at the default knob (+33 %) runs about 14 times faster.

**The cost of the switch:** Weight (Bold / Fine) is gone; the frames are always Bold, and the Tight Frames
preset draws in Bold. Weight was picked for this test because it touches one line of the pattern code and only
one preset uses it. Which control to give up in a release is Ron's decision.

Drift is still a speed. A saw on it gives a steady acceleration each way and an instant reversal, so it still
reads as a bounce; for a picture that follows the wave itself, see `droste_diag2`.

## In the code

`p_frame` only: `s_resp` is latched from S10; state 36 also forms `s_lnp = 130 x (|knob - 512| - 24)`; state 44
loads either that or the curve's mantissa and octave. `s_fine` is a constant '0'. Latency 44, as Droste.


## Build

Stock LZX build (`./build_programs.sh ron droste_diag3`, router1), `[firmware] seed = 44` (Droste's seed,
kept), 2026-12-26. All 8 configs pass; vmprog `out/rev_b/ron/droste_diag3.vmprog`.

| Config | Fmax (post-route) | LC | Block RAM |
|---|---|---|---|
| HD Analog | 88.35 MHz | 6,714 | 15 |
| SD Analog | 82.97 MHz | 6,763 | 16 |
| HD HDMI | 85.59 MHz | 6,667 | 15 |
| SD HDMI | 80.35 MHz | 6,691 | 16 |
| HD Dual | 85.93 MHz | 6,814 | 16 |
| SD Dual | 82.22 MHz | 6,952 | 19 |
| HD Standalone | 81.66 MHz | 6,702 | 15 |
| SD Standalone | 82.48 MHz | 6,883 | 18 |

HD needs 74.25 MHz, SD 27 MHz. HD Standalone took 402 s where the others took about 90 s: the time fits one
300-s kill on seed 44 and a route on the stock fallback seed 45. Not simulated.
