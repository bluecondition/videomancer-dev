# Dendrite: the Julia set, live

**v0.1.1 built 2026-11-29, not flashed.** Tenbit 1. z -> z^2 + c iterated per sample in an unrolled pipeline at
the full HD clock, drawn from what each orbit touches: Pickover axis traps (luminous filaments), the binary
decomposition, escape bands that carry on as rings inside the filled set. The camera bends c per pixel and lights
the bands with its own picture. Presets are hand-written placeholders.

**v0.1.1 against v0.1.0** (the coordinator's review): the camera now lights the band layer, so the subject reads
as a luminous tonal image behind the filaments; Lace shows the cell checker, Biomorph is redrawn as Pickover's
organisms; every odd line on progressive rasters repeats the line above, so no feature is one row tall; and the
design was trimmed from 7,323-7,334 LC to about 7,220 (a 7-bit trap, all three units' squarers truncated, the
camera ring removed, the luma 13/16 folded into the palettes, smaller registers).

## The machine

- **Per pixel.** A zoomed view of the complex plane: u += du along the line (Q4.23), v per line (v += dvl at the end
  of each line), in virtual 1080-line coordinates (du = s xs / 2, dvl = s ys / 256; SD shows the centre 1440
  virtual px).
- **The engine samples every second pixel (960 samples across at 1080p, 640 at 720p, 360 at SD), with six
  iterations per sample.** Three iteration units of two clocks each; a loop register takes a new sample on an even
  column and the chain's first pass coming back on an odd one (a 7-clock loop), so every sample passes twice:
  iterations 0..2, then 3..5.
  - Clock A: the ones' complement magnitudes |x|, |y|, |x + y|; three truncated folded squarers (the top 11 / 11 /
    12 bits at Q.10, shifted back; explicit partial-product rows, a balanced tree of narrow adds, the low columns
    dropped, the truncation centred); the size test (|x| or |y| >= 2); the trap candidate min(|x|, |y|) (7 bits,
    2^-10, saturating at 0.125; 127 when the size test fails); the conjugation rule.
  - Clock B: re = X - Y + cr, im = (S - X) + (ci - Y) = 2xy + ci, s' = (S - 2Y) + (cr + ci) = re + im; the escape
    test (|z|^2 = X + Y <= 4 and not the size test); the statistics: the trap minimum and the iteration it came
    from (iterations 1..5), the escape count, and the last live iterate's sign of Im z and |z|^2 (5 bits).
  - Ship and Conjugate need no sign muxes: Ship squares |x| + i|y|, which is z^2 conjugated when xy < 0;
    Conjugate iterates conj(z)^2 + c, which is z^2 + conj(c) on the even iterations. Followed in the conjugated
    frame, both are the plain iteration with ci complemented on the iterations named. The carried ci keeps a
    "complemented" bit.
- **Per sample: colour.** level = 31 - (t W3 >> 10) (0 off the trap; W3 = 1 / the weight); the level's slope to the
  sample on the left and from the line above (a 1024 x 8 level store) gives the density fade (where the level falls
  faster than about 4 per pixel the filament is under ~2.5 px: it dims toward a floor of 4) and the Glass bevel; the
  band index nu = 8 n + G(|z|^2) (G = 1 - log2 log2 |z|^2 above 2, linear inside, so the bands continue as rings
  inside the filled set); the Mode turns these into a ground index (tone 5 bits x dark 3 bits) and an ink index
  (hue 3 bits x level 5 bits); the camera then lights the band layer (see Video); two palette ROMs, added. The odd
  pixel of each pair takes the mean of its sample's luma and the next; chroma is held per sample.
- **Line pairs (progressive rasters).** Each even line's two palette addresses go into a 1024 x 16 line store and
  the odd line below replays them, so the picture is drawn in row pairs: no filament, band edge or cell edge is one
  row tall (vertical resolution 540 rows at 1080p, 360 at 720p). Interlaced timings (480i, 576i, 1080i) skip it:
  the core shows each field line on two frame lines already.
- **Per field (vblank zone).** One shared serial glide for K2..K6 and P12; a 256-word field ROM gives the view scale
  (K4, interpolated over its low 5 bits by one serial multiply), the trap scale W3 (K5) and a sine for the c
  ellipse; the P12 path (65 points) interpolated by two serial multiplies; dvl, the line start u0 and v0: six
  serial-multiplier slots in all.
- **Stored.** Palette ROMs 2 x 512 x 32 (8 EBR), path table (2), field ROM (2), the level line store (2), the
  camera cell store (1), the line-pair store (4), output filter rings (4), sync ring (1): 24 EBR.

## What it draws

At the defaults (Stalks, Phosphor, P12 at the San Marco end of the seahorse valley, no camera input): a Julia set
drawn as a web of luminous neon filaments, cyan, azure, violet and magenta by the iteration each one comes from,
white-hot where they are densest, over deep indigo bands that ring the set and carry on inside it. Large bold arcs
sweep to the frame's corners, nested arches and spiked fans crowd toward the set's boundary, and the finest
branches dim into a soft glow instead of breaking up. It moves by itself: c circles a small ellipse (0.015 in c,
11 s and 17 s on the two axes), so arms curl, pinch and reconnect, and the band and filament hues drift (7 s).
With a camera at K6 100 % the subject appears as a luminous picture in the bands, in magenta, sky and rose, under
the filaments, and the web bends around it.

## Controls

| Control | What it does | Range |
|---|---|---|
| K1 Mode | what is drawn from the orbit: **Stalks** (axis-trap filaments over dim bands) / **Cells** (the binary decomposition: the last live iterate's Im sign x the band, faint stalk edges) / **Lace** (bright stalks over the cell checker, the checker at a lower contrast) / **Bands** (smooth escape bands, the binary split as a second tone) / **Rays** (four-way fans: Im sign x band parity, stalk edges) / **Bubbles** (every band shaded as a tube, a specular line) / **Biomorph** (Pickover's organisms: dark bodies wherever the orbit came near an axis, on a flat ground, the bodies' panes coloured by the iteration of the closest approach) / **Glass** (the trap's level as a height field, lit from the top left, over bands) | 8 equal zones, edge hysteresis except at the ends |
| K2 Real | real part of c, about the P12 path point (Mandelbrot plane: z0) | +-0.30, +-8 deadband |
| K3 Imag | imaginary part of c (Mandelbrot plane: z0) | +-0.30, +-8 deadband |
| K4 Zoom | the view scale about the screen centre | 1x .. 3x, logarithmic |
| K5 Weight | the trap width: fine filaments .. broad ribbons (Cells / Rays: the edge weight; Biomorph: the bodies' size) | 0.012 .. 0.12 |
| K6 Camera | the camera into c and into the band layer's light (see Video) | 0 .. 100 %, default 100 % |
| S7 Map | **Julia** (z^2 + c) / **Ship** (the Burning Ship family; in the Julia plane c also moves 0.3 down, where its webs are richest) | |
| S8 Plane | **Julia** (c fixed, z0 = the pixel) / **Mandelbrot** (c = the pixel, z0 = K2 / K3 + the ellipse; the view centre follows the P12 point along the set's edge) | |
| S9 Conjugate | **Off** / **On** (the tricorn / Mandelbar family) | |
| S10 Palette | **Phosphor** (luminous filaments on deep jewel-toned bands) / **Enamel** (bright flat enamel tones, the web as dark leading) | |
| S11 Source | **Video** / **Osc** | |
| P12 Morph | c travels the edge of the Mandelbrot set: 0 % the cauliflower (c = 0.27), the elephant valley, the cardioid's upper edge, the rabbit (37 %), between the bulbs, the seahorse valley (62 %), San Marco (74 %), up the antenna, 100 % the dendrite c = i (lightning) | glided |

## Video

- **Video (default).** Camera luma ((Y >> 2) - 16) through 8-px cells, a vertical one-pole slew (1/16 per line at
  HD, 1/8 at progressive SD and 1080i, 1/4 at interlaced SD; one 12-bit state per cell in a block RAM) and a
  horizontal one-pole slew (1/8 per pixel), times K6. It does two things:
  - **It bends c** per pixel along (-1, +1), up to about 0.23 per component at full white, so every pixel draws the
    Julia set of its own constant and the subject warps the web (unchanged from v0.1.0).
  - **It lights the band layer.** l5 = the camera term / 16 (0 .. 31; white reads about 26) picks a luminous fill
    from a contrast curve, brightness 0.8 (l5 / 22)^1.5 (dark fur stays dark, the light reads as light), drawn as
    ink under the filaments (whichever is brighter wins) in the band's hue, taken from four ink hues of near-equal
    luma (magenta, sky, azure, rose) so the hue changes with the iteration but the brightness follows the picture;
    the ground darkens by l5 / 4 steps under the light. In Enamel the fill is a pale veil over the enamel.
  - Black input and K6 0 % give exactly the black-input picture (the fill and the darkening are zero at l5 = 0).
  - bear.png at K6 100 %: the head outline, both ears, eyes, muzzle and nose read clearly in every Mode in
    Phosphor, and the face (eyes, nose, muzzle) in Enamel (`camera.png`; RTL frame `v11_bear.png`). K6 0 / 25 / 50 /
    100 % is a smooth series.
- **Osc.** A diagonal triangle field of the view's own coordinates (u + v), drifting one step a field, at twice the
  camera's gain: diagonal bands of light in the bands and a c that changes across them.

## Engine

- Stages: 1 beam; 2 entry (Julia / Mandelbrot inputs, + camera, s0); 3 the loop register; 4..9 the three units
  (pass 1), 10..16 pass 2; 17 the sample's statistics, held for its two pixels; 18 the level product; 19 the level;
  20 the slopes; 21 the fade / bevel / band phase, the camera's fill level; 22 the palette addresses (Mode, then
  the camera's light); 23 block RAM (an odd line of a pair addresses the ROMs from the line-pair store); 24 fabric
  copy; 25 ground + ink; 26..27 the pair interpolation and the black-off; 28..31 output conditioning; 32 a plain
  register; 33 the blanking gate. C_LAT = processing_delay_clks = 32 in every mode and switch state.
- Words: z Q4.11 (16 bits), s = x + y Q2.11 (14), c Q2.11 (14), squares Q.10 shifted back (13 / 13 / 15), trap 7
  bits, level 5 bits, band index Q3 (7 bits). Multipliers: none in the iteration (nine squarers); the colour
  stage's trap x W3 (7 x 10); the camera's luma x K6 (7 x 5); one serial multiplier per field.
- Output conditioning: U, V one [1 2 2 2 2 2 2 2 1]/16 running-sum box (per-line resync) then 4 pixels of delay;
  Y [1 2 1]/4 from the same ring, aligned; the luma 13/16 toward black is folded into the palettes (drawn luma at
  most 776).
- Contracts: generated avid; one latency; virtual 1080-line coordinates; colours in the hardware convention (U = Cr,
  V = Cb); vblank zone = no avid for 1024 clocks; line pairs from the timing ID, latched per field.

## Resolution

1080p is the design raster. **720p** shows the same picture (the view is in virtual 1080-line units) at 640 samples
a line and 360 row pairs, so the finest filaments fade a little earlier into the density glow. **SD** shows the
centre 4:3 of the same picture at 360 samples a line: softer, and the density fade removes more of the finest
filaments; 480i draws field lines (4.4 virtual lines each, each shown on two frame lines by the core). **1080i**
draws each field as the whole picture in 540 lines (field_n is not used), the same picture as 720p and 1080p.
Line pairs apply to the progressive rasters only, so 1080p, 720p and 480i / 1080i all end up with each drawn row
at least two frame lines tall. Horizontal resolution is half the pixel rate everywhere (one sample per two pixels,
interpolated).

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI: the builder's router2 s1 (HSYNC -0.48 ns, data <= -1.42) was outside the +1.0..+2.3 ns window; router1 + router2 seeds 1-40 gave 9 window placements. Installed **router1 seed 40** (HSYNC +1.76 ns, data <= -1.90 ns, 87.75 MHz: mid-window with the best data margin and timing; the auto-pick router2 s27 at +2.23 ns sat at the window's upper edge). HD Analog: router1 seed 4 (84.66 MHz; HDMI +0.28 / <= -0.82, analog -1.50 / <= -0.86) and HD Dual: router1 seed 4 (85.39 MHz; HDMI -1.15 / <= -1.54) replace the builder's router2 s1, whose skew the router1 screen cannot identify. A plain rebuild gives the builder's placements again: re-run .heirloom_work/skew_tools/install.sh dendrite router1 40 hd_hdmi, router1 4 hd_analog, router1 4 hd_dual. Ranking: .tenbit_work/skew/dendrite_rank.txt.

- **v0.1.1 built 2026-11-29 with the default router2, all six configs on seed 1, not flashed.** Rebuild:
  `.kinetic_work/tools/build_queue.sh tenbit dendrite` -> `out/rev_b/ron/tenbit/dendrite.vmprog` (498,715 bytes).
  iceunpack OK x6. Post-route Fmax (the builder's routed figure; every config passed on its first seed):

  | Config | Router / seed | Fmax (MHz) | LC |
  |---|---|---|---|
  | HD Analog | router2 / 1 | 79.31 | 7,220 |
  | SD Analog | router2 / 1 | 85.85 | 7,232 |
  | HD HDMI | router2 / 1 | 78.47 | 7,216 |
  | SD HDMI | router2 / 1 | 80.25 | 7,231 |
  | HD Dual | router2 / 1 | 81.68 | 7,243 |
  | SD Dual | router2 / 1 | 61.94 | 7,245 |

  7,216 - 7,245 / 7,680 LC (94.0 - 94.3 %), under the 7,250 ceiling; 24 / 32 EBR. v0.1.0 was 7,323 - 7,334 LC,
  21 EBR, HD 79.4 - 87.1 MHz.
- **Fit history (v0.1.1).** The new features (camera light, line-pair store and its address mux, Biomorph) first
  packed at 7,368 LC; then the 7-bit trap, the K2 / K3 offsets scaled in place (-28 FF), the line-pair store
  written straight from the ROM address registers, the camera ring removed, unit 0's squarers truncated, the luma
  13/16 folded into the palettes (7,250), and the camera gain / Osc trims (7,220 in the pack).

- **Checks** (working files in `.tenbit_work/rb_dendrite/`):
  - GHDL analysis clean; `scan.py`: 0 integer-minus-signed sites; `emulate_transparency` 0 in the full-design
    synthesis; full-design pack (HD Analog netlist, nextpnr pack-only): 7,220 / 7,680 LC, 24 / 32 EBR.
  - GHDL decimation 1, black input (a sim-only copy with the knob glide bypassed, `simx.sh`) against the integer model
    `imodel.py`: **bit-exact** (0 differing pixels, rows 1 on, the tester's 4-px capture shift) for the defaults
    at 720p (`rtl_default.png`) and 1080p (`hd_default.png`), both 480i fields (`sd_default.png`), both 1080i fields
    (`i1080_default.png`), Lace + Mandelbrot + Conjugate at P12 450 (`v11_lace`), Biomorph + Ship with K2 620 / K3
    430 (`v11_bio`), Biomorph + Enamel at P12 100 % / K4 900 (`v11_bioen`), Cells + Enamel (`v11_cellen`), Rays +
    Enamel + Conjugate (`v11_raysen`). Every progressive RTL frame has identical row pairs.
  - Camera: the RTL bear frame (`v11_bear.png`, K6 100 %) matches the model in structure (51.6 % of pixels
    identical, mean |dY| 17.5 codes; the model's camera path is approximate: cell timing, the slews' start-up and
    the image resampling).
  - Thin-line check (`thincheck.py`, model, 44 cases x 2 fields: the defaults, both P12 ends, S11 Osc, every Mode,
    the 16 S7-S10 combinations (each switch alone among them), every Mode at both P12 ends): **0 runs of 24 px or
    more** (v0.1.0: 18 of 43 cases, longest 56 px). By construction on the progressive rasters (every row pair is
    identical); the RTL frames above show 0 as well.
  - `sheet.png` (the Mode row: eight different pictures), `strip.png`, `camera.png`, `presets.png`: integer model,
    720p. `cmp_final.png`: proto / model / RTL defaults, the RTL camera frame, Lace and Biomorph.

## Cut / deviations

- **The engine samples every second pixel (960 samples across at 1080p), with six iterations**, not the 8-10 the
  spec's paper sizing assumed: one iteration unit (three squarers, the combine, the statistics, c carried)
  measured ~830 LC and the shell plus colour ~4,500 LC. The trap of the deepest iteration (z6) is not drawn.
- **Line pairs halve the vertical resolution on progressive rasters** (540 drawn rows at 1080p, 360 at 720p) so no
  feature is a single row; a near-horizontal filament steps in 2-row pairs at 100 %.
- **All three units square the top bits at Q.10** (v0.1.0 kept unit 0 at full precision; a v0.1.1 fit cut, ~90 LC):
  identical at 1x, a little more grain at 3x zoom, most visible in Glass.
- **7-bit trap** (2^-10 steps; the level is unchanged in scale).
- **The camera's light uses s_cam as it stands at the colour stage** (19 pixels on from the sample, no delay ring):
  inside the slewed camera term this is invisible, and it saved a block RAM.
- **Osc drives at full triangle amplitude** (about 15 % stronger than v0.1.0), and the camera gain multiply takes
  7 bits of the slewed luma.
- **No ring trap.** Bubbles is the band field shaded as tubes instead.
- **Cells / Rays / Biomorph use the trap itself** for their edges and bodies; Rays splits by the band's parity
  instead of the sign of Re z.
- **The view does not sway** (no rotation hardware); the motion is the c ellipse (11 s / 17 s) and the hue drift
  (7 s).
- **Density fade from the level's slope** (left sample and the line above), not from a tracked log-derivative.
- **Half-rate sampling shows at the density limit:** the thinnest surviving filaments can bead at 2 px, and wide
  glows at 3x zoom show the 32 ink levels as faint contour steps.
- In the Mandelbrot plane the trap stops at Re c = -2 (the size test gates it), a straight edge at the far left.
