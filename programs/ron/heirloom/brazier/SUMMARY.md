# Brazier — a violet nested diamond breathing over a red ground of crescents, fins and flames

**v0.3.0 (2026-12-16): uniform Heirloom controls, not flashed.** Bulk run (no per-program review; calls made by the
rollout brief's rules).
| Was (v0.2.0) | Now (v0.3.0) |
|---|---|
| S10 Colours Violet / Copper (Copper = the diamond's U and V exchanged at stage 13) | **K5 Palette**, 10 steps: Photo / Copper / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold (default Photo) |
| K5 Size: diamond zoom x0.3 .. x3.3 (exponential, 512 = the still), glided, default 855 | **S10 Size Large / Photo**: Large = the old default 855 (x2.21, kd 116, bit-identical), Photo = 512 (x1, the still's size); instant, default Large |
| K6 Etch, default 540 | **K6 Camera**, default 1023 (name and default; it was already one job: camera / Osc luma pushes the diamond field and the fin phase) |
| S8 Flames Rose / Ember | **S8 Flames Rose / Orange** (name only: "Ember" is a K5 step) |
| S11 Source default Video | **default Osc** (TOML) |
| K4 Breath | **kept** (brief rule 4): Ron asked for it as a hand-played control on 2026-11-21 ("make k4 do the same thing but as a performance control"), so it is not reverted to Speed |

- **K5 Palette** is yolk's: `s_k5p` = knob x 10 (shift-add, registered every clock), step = bits 13..10, taken an
  eighth of a step inside the zone, ends excepted; the Copper flag (`s_copper`, the old S10 swap at stage 13) and the
  shared-on flag are set from the NEW step in the same field it latches. The default is index 0 (Photo), so no
  start-up override is needed. Steps 2..9 recolour the finished picture from `C_KPAL` (512 x 16, 2 EBR;
  `kpal_snippet` pasted unchanged into `brazier.py`, post13 = True: the output still scales luma 13/16 after it) in a
  4-clock stage (16..19, `p_kpal`) between the stage-15 compose and the output conditioning, black off the generated
  avid; the chroma box and its resync history now read the palette stage. Brazier's colours come from three ROMs
  (ring, fin, ground) with no single scalar index, so it uses the shared table; it fits (block RAM below).
- **Displaced control (K5 Size):** no pair in `pairs.txt`, so a two-way switch on the freed S10. First setting = the
  TOML default 855 (Ron's HW-captured default: the diamond fills the frame, fins at the corners). Second = 512, the
  still's own zoom (x1): the photo's composition, a whole diamond among the crescents, fins and flames, fully live
  (Breath, Melt, Twin, Camera). 512 rather than the small end because it is the photo's framing and is still 2.2x
  different. Sequencer slot 8 keeps the serial multiply, on constant operands (343 / 0). The K5 glide channel is gone;
  the K4 channel now finishes 4 clocks earlier, still after its zc-17 read, so K4 lags one field as before.
- **Rule 4:** `s_ot` widened 8 -> 11 bits (its only other use is the per-field increment): 2048 x 128 and 2048 x 96
  are whole Osc lattice periods, so the lattice no longer jumps half a period every 256 fields; drift speed unchanged.
- **Rule 6 (dupin):** the v0.2.0 netlists had one LUT with a duplicated input (HD Analog, SD Dual; SD HDMI another of
  the same kind): the V-profile interpolation at `e_lc` 8, `(v_a >> 1) + (v_a >> 2)` on a 13-bit difference whose
  bits 10..12 are all the borrow net. Now the step is held as d + 1024 (11 bits, no sign bits) and registered at
  `e_lc` 8 (`e_vb`); the interpolation and the add to `e_va` (less 256 t on its top three bits) run at `e_lc` 9.
  `e_vp` is bit-exact with v0.2.0 for every 10-bit operand pair and all four sub-steps (4.2 M cases,
  `.heirloom_work/rb_brazier/vp_check_v030.py`). dupin after: 0 in the program (the core's two Standalone carries
  remain).
- **Timing restructure (one):** the first build (one-clock version of the rewrite) missed HD: HD Analog 73.37, HD Dual
  72.83, HD Standalone 68.72 MHz (log `.heirloom_work/uniformity/rollout/builds/brazier_try1.log`). The critical path was that
  step: ROM RDATA -> subtract -> shifted sum -> offset -> add in one clock (13.6 ns, 9.2 of it routing). Splitting
  it over `e_lc` 8 / 9 (above) closed it; the line engine had the idle clock.
- **Presets:** Twin Embers S10 Copper -> K5 154 (Copper; S8 Orange and S7 Twin as before). Tunnel K5 Size 900
  (x2.46) -> S10 Large (x2.21, nearer than Photo; in presets_to_redial). Photo, Still Diamond, Liquid and Torn Signal
  set none of the moved controls. None sets S11 or K6, so all open at Osc and Camera 100 %; none is named for the
  camera and no two become identical.
- **Latency 20 -> 24** in every mode (palette gate `s_gav_sr(16)`, box resync history from it, output gate
  `s_gav_sr(22)`, avid and sync taps (23)); `processing_delay_clks = 24`.
- **Cost** (standalone synthesis, v0.2.0 -> v0.3.0): LUT 3,481 -> 3,496 (+15), CARRY 1,224 -> 1,247, DFF 2,903 ->
  3,077 (+174), RAM 24 -> 26. `emulate_transparency` 1 -> 1 (the line buffer, which keeps read-before-write on
  purpose; C_KPAL is a ROM).
- **Block RAM** (nextpnr, build log): HD Analog 24 -> **26**, SD Dual 28 -> **30** (v0.2.0 on the stock core, from
  synthesis; the v0.2.0 old-core build log read 24 everywhere). v0.3.0 per config: HD Analog 26, SD Analog 27,
  HD HDMI 26, SD HDMI 29, HD Dual 27, SD Dual 30, HD Standalone 26, SD Standalone 29.
- **Build** (stock flow, router1, 8 configs): HD Analog 86.48 / HD HDMI 87.37 / HD Dual 84.43 / HD Standalone 87.48 MHz,
  SD Analog 83.74 / SD HDMI 88.40 / SD Dual 92.06 / SD Standalone 84.40; 6,562-6,803 LC (85.4-88.6 %). Seed 1 except
  **SD Standalone: seed 1 stalled 300 s (the core's Standalone self-add), passed on the stock fallback seed 2**.
  iceunpack OK x8; config binary matches a fresh converter run. vmprog `out/rev_b/ron/heirloom/brazier.vmprog`;
  v0.2.0 archived in `out/rev_b/ron/_archive/heirloom_2026-12-15/brazier_v0.2.0.vmprog` (that one carries the
  v0.2.0 HD skew re-seeds below; this build ships the builder's seeds, per the 12-05 rule).
- **HD HDMI reading** (router1 s1, the builder's seed; record only): Fmax 87.37 MHz | HDMI hs-clk +0.58, data
  -2.73..-1.02 | analog hs-clk +0.96, data -1.04..+0.71 (same bitstream as shipped).
- **On hardware:** the default now opens in Osc at Camera 100 %: the etch gain is 318 (was 88 at Ron's captured 540),
  so the lattice pushes the rings up to ~1,190 px and frays the fins by up to ~1.2 fin cycles, much more bent than
  the v0.2.0 default.

**v0.1.0 built 2026-11-09, NOT flashed.** Heirloom from the video clips (phase 3), made from the still
`photos/vid/WIN_20230930_01_37_53_t0p5.png` (clip WIN_20230930_01_37_53, 13.3 s, frame at 0.5 s; the same look in clip
01_38_42, no other looks). A blue / violet nested diamond with glowing pink rims and red / green fringes is keyed over a
vertical ground ramp (near black at the top, bright red at the bottom). Three rows of keyed fins ride the ground: grey
crescents hanging from the top edge, violet-pink fins across the middle (stretched into long spikes on the right), and
magenta flames rising from the bottom. Presets are hand-written placeholders.

## Reading of the photo (measured)
Working files: `.heirloom_work/rb_brazier/` (`notes.md`; `pal16_*` = palfit k = 16; `fins.py` / `finfit*.py` /
`midfit.py` / `ffit.py` / `orgfit.py` = the fin fit; `resets.py` / `runs.py` / `dfit.py` = the diamond rings;
`qstat.py` = colour classes by quadrant; `proto*.py` = float protos; `imodel.py` = the integer model of the RTL).
- **Ground.** The red channel follows the height: 35 at the top, 8 at y 240 (the darkest, slightly green-black), 50 at
  y 510, 98 at 720, 171 at 960, 190 at the bottom. Green is 14-16 at the top and about 5 at the bottom; blue is 0.
- **Fins: one ramp, frequency-modulated, wrapped and keyed.** Every rim (the hard right edge of a fin) lies on an
  integer of phi = F(y) (x + 134) + 0.7786, with F(y) = (1/226.66 px) (1 − 0.1408 cos(2 pi (y − 338) / 570)).
  - The per-row fin period fits this cosine to rms 1.3 px over all three rows (198.6 px at y 50 and y 600, 263 px at
    y 900).
  - The rims fit to rms 8 px.
  - The phase origin is fixed at x = −134, so the shapes skew more toward the right edge. That is why the right-hand
    crescents hook and the right-hand middle fins become long spikes.
- **Fin keys.** A fin is lit where frac(phi) > T(y), and every other fin adds 0.25 to the threshold (a sub-octave), so
  big and small fins alternate. T was measured per row:
  - top row: 0.407 + 0.0043 y (big crescents reach y 124, small ones y 66);
  - middle row: a dip to 0.46 at y 510;
  - bottom row: 0.963 at y 856, falling to 0 at y 1036, where the big and small flames merge.
- **Fin colours.** Fitted by 1 − frac(phi) (64 bins per row). Each fin has a bright rim at the reset: lavender-white
  (153, 149, 170), pink-white (215, 80, 250) or (240, 50, 250). Behind the rim:
  - crescents: grey (88, 86, 102) brightening to (104, 112, 108) at the leading edge;
  - middle fins: violet (183, 8, 255) warming to (202, 34, 244);
  - flames: pure magenta (255, 0, 255) with a violet dip near the rim.
- **Diamond.** Centre (1012-1020, 515). The field is D = |x − cx| + V(y):
  - above the centre, V = 0.95 (515 − y);
  - below it the sides steepen, and V = 522 (1 − exp(−(y − 515)/400)) fits ring 2 and the outer boundary at
    y 600 / 700 / 800 / 900 to within about 10 px.
- **Ring resets** (pink-white rim plus red/green fringe) sit at D = 86 (the inner diamond), 398 (ring 2, apex at y 85)
  and 575 (the outer boundary, keyed). The cubic g = 0.45 + 7.859e-3 D − 1.897e-5 D² + 2.263e-8 D³ passes through all
  three.
- **Ring palette.** Outward from each reset: pink-white rim (≈ 3 % of the cycle), magenta, violet (163, 8, 252) /
  (84, 5, 243), blue (19, 7, 203), navy (14, 11, 97), black (12, 15, 5), then green (39, 63, 17) and dark red
  (105, 8, 3) just inside the next reset.
  - Right of the centre the gradient runs the other way: a pink rim on the inner side, red/green outside, and a pink
    outer boundary that merges into the spikes.
  - The colour mix changes with height. At the top: black 34 %, navy 18 %, green 16 %. In the lower quadrants: violet
    36 %, blue 21 %, magenta 11-15 %.
- **Texture.** Edges are jagged by small horizontal offsets held over a few lines. Chunks at the top are torn (a green
  blob at x 950-1060, y 230-330, and a lavender lump at the top right). The violet is finely striated and the chroma
  is soft.
- **Palette shares** (palfit): black-green (12, 15, 5) 14 %, browns 20 %, magenta (243, 7, 253) 9 %, reds 22 %,
  violets 11 %, blue / navy 10 %, green 3.7 %, lavender-grey 2.4 %.
- **Integer model vs the still at defaults (1080p):**
  - mean |RGB| difference 24.2;
  - the 4 × 4 region means agree to 1-17 levels;
  - luma mean 43.7 vs 42.9, luma sd 34.3 vs 34.5;
  - the colour-class shares per quadrant are within a few % (`qstat.py`).

## Motion in the clip
- **One LFO with a 5.5 s period drives everything.** The fin parameters at t = 0.5 s and t = 6.0 s are identical to
  within 1 px.
- **Fins: the FM wave scrolls down.** A row's fin period swings between 199 and 261 px: the top row peaks at
  t = 2.75 s, row 960 at 1.2 s and row 1020 at 1.75 s. That is the vertical cosine moving down at 103.6 lines/s, one
  570-line wavelength per cycle. The phase at x = −134 never moves, so the fins hook, stretch into slashes and flatten
  from the right while the left-hand ones barely shift (`finmot.py`).
- **Diamond: it breathes** (keyframes from the 2 fps sheets, phase 0 = the still):
  - **Squeeze.** It narrows (kx 1.0 → 1.12 at phase 0.18 → 1.9 at 0.36), the wobble grows, and it becomes a wavy
    sliver (kx ≈ 2.8-3.2 at 0.45-0.5) with liquid tearing.
  - **Drop.** It falls away and re-appears from below, flat-topped with pillars inside (centre at y ≈ 950-1000 at
    0.55-0.64).
  - **Rise.** It climbs back: the top edge is at y 380 at phase 0.73, 280 at 0.82 and 200 at 0.91, then the still
    again.
- **In the program.**
  - The LFO advances once per field. At K4 = 700 it takes 198 / 65536 of a cycle per field, a 5.5 s period at 60 Hz
    (6.6 s at 50 Hz).
  - The fin wave phase is θ = (y − 338)/570 − L.
  - A 256-entry breath table holds (kx − 1, centre drop, wobble, jitter) for one LFO cycle, scaled by Melt.
  - RTL frames with the LFO preset to +0.5 s and +1.0 s move like the clip's m-frames (`cmp_motion_rtl.png`). The
    RTL frame at phase 0.45 shows the sliver, and its fins match the clip at t = 3.0 s (`cmp_br45.png`).

## What it does
1. **Ground.** A per-line colour from a 256-entry table (the measured ramp), which also carries the fin row
   (crescent / fin / flame).
2. **Fins.**
   - A phase accumulator, phi += F(y)·xs per pixel, starts each line at F(y) (x0 + 268 − 2·slip) + 0.7786.
   - The line's frequency is F = F0 ∓ A |cos θ| (Sweep sets A).
   - A fin is lit where the phase's top byte is greater than T(y), or T(y) + 64 on odd fins (the phase's integer
     bit).
   - The colour comes from a 256 × 32 palette indexed by row and 1 − frac(phi).
3. **Diamond.**
   - A signed beam accumulator S = KX (cx(y) − x) gives |S| plus the line's V term (plus Etch × luma) = D, in
     quarter px.
   - D/2 px indexes a 1024-entry ring table holding frac(m·g(D)). A cubic forward-difference DDA refills it every
     vblank from Rings.
   - The colour index is the table's top 6 bits, inverted right of the centre (S < 0). A 512 × 32 ring palette has
     8 vertical zones: greener and darker at the top, magenta at the bottom.
   - The diamond is keyed at D < 575 px. A dark outline (the ground at half level) runs to 589 px, under the fins.
4. **Per-line distortions.**
   - Wobble: Melt × breath × sin(y/240 + 2L).
   - Jitter: ±(r × jit)/128 px, redrawn every 8 virtual lines.
   - Tears: ±(r × jit)/32 px, 1 band in 32, lasting 2-9 bands.
   - Slip (S9): ±0-255 px on 1 band in 4, bands of 16 virtual lines, shifting the diamond and the fins together.
5. **Compose.** Diamond over fins over outline over ground, with Copper (diamond U↔V) and Ember (fin Cb inverted)
   applied here.
6. **Output conditioning.** Chroma through a [1 2 2 2 2 2 2 2 1]/16 box with the running-sum resync, luma [1 2 1] on
   the same centre, luma 13/16, then the blanking gate. Palettes are pre-scaled 16/13 and capped at 940.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Rings | the diamond's ring density, ×1/4 .. ×4 (exponential, 512 = the still). 0 = one huge soft gradient diamond; 1023 = about 12 nested rings inside the same outline |
| K2 Fins | fin count across all three rows, ×0.35 .. ×2.8 (512 = the still). 0 = a few wide crescents and flames; 1023 = a dense comb of thin fins and slashes |
| K3 Sweep | the fins' FM depth (the vertical cosine), 0 .. 2.8× the still (360). 0 = identical upright fins and crescents; 1023 = long horizontal slashes and hooks |
| K4 Breath | (v0.2.0; was Speed) a performance control: sets the phase of the clip's cycle directly, glided. 512 ±8 = the still; right = the squeeze into the sliver (1023 = half a cycle: the sliver starting to drop); left = the rise played backward (the diamond sinks, widening); the fins' FM wave scrolls down (right) / up (left) by up to half its 570-line wavelength. No automatic motion |
| K5 Size | diamond zoom, 0.3× .. 3.3× (512 = the still). 0 = a small diamond among the fins; 1023 = the diamond fills the frame |
| K6 Etch | how far the camera (or the Osc) pushes the diamond field (0 .. 64 px per luma step, square law; 300 ≈ 5 px per step, 80 px at full luma) and the fin phase |
| S7 Twin | one diamond / two half-size diamonds side by side |
| S8 Flames | Rose (the still) / Ember: the fins' Cb is inverted, giving orange-red flames and fins (the grey crescents stay grey) |
| S9 Slip | Off (the still's small jitter) / On: sync slips tear whole 16-line bands of the diamond and the fins sideways by up to 255 px |
| S10 Colours | Violet (the still) / Copper: the diamond's U and V are swapped, giving red / orange rings with blue fringes |
| S11 Source | Video / Osc |
| P12 Melt | breath depth plus wobble plus tear. 0 % = a crisp, still, geometric nested diamond; 512 = the clip; 100 % = twice the clip: a liquid, writhing sliver that drops right out of frame on each breath |

## Video
- **Video mode (the default).** The camera luma, as (Y >> 2) − 16 → top 4 bits, comes from a one-line buffer (2048 × 4).
  - It is added to the diamond field, so bright areas push the rings and the outline inward and the picture shows
    through as warped contours.
  - It is also added, at gd/4096 cycle per luma step (0.08 cycle at full luma at the default Etch), to the fin phase,
    so the fins fray along the picture's edges.
  - At the default Etch the composition still reads.
  - With no input, Video mode is the still (RTL with a black input is bit-exact with the integer model).
- **Osc mode.** A 2-D triangle lattice (160 × 135 virtual px, drifting) feeds the same path, so the rings crinkle into
  a lattice of bumps. Etch stays live.

## Engine
- **Per-field sequencer (vblank zone).**
  - One serial shift-add multiplier: 20 slots, 18 iterations, slot decoded two clocks ahead.
  - A shared glide for K1, K2, K3, K5, K6 and P12.
  - A 256-entry exp2 ROM for the exponential controls (rings m, fin F0, size kd).
  - Per field it computes:
    - the ring DDA's Q0, D1, D2 and D3 (m × constants);
    - F0, and A = F0 × Sweep × 205 / 2^19;
    - kd;
    - the breath entry at the LFO phase times Melt (kx − 1, the centre drop, wobble, jitter);
    - KX = kd (1 + kxe) (×2 for Twin) and KX × xs;
    - the etch gain Etch²/4096;
    - the LFO step from Speed² × 201 / 2^15;
    - the per-line wave steps;
    - the twin reload KX × 1960.
  - The ring table fill runs at zc 600-1624 and the line-0 kick at zc 1700.
- **Per-line engine.** It is kicked at each line start and computes the NEXT line in about 90 clocks (SD's line is 858):
  - cos / sin from a 512 × 16 ROM (sine plus the V profile, the profile interpolated over its 4-line steps);
  - Fl and its pixel step, and the fin start phase;
  - wobble, jitter and tears from xorshift32, and slip;
  - the centre cx, V × KV, and S0 = KX (cx − x0);
  - the ground colour, threshold and zone.
- **Beam.** A 28-bit signed S accumulator (Twin adds KX × 1960 where x crosses the centre) and a 25-bit fin phase.
- **Pixel path (15 stages).**
  1. Beam.
  2. |S| >> 7 (ones' complement) and side.
  3. + V.
  4. Luma.
  5. Etch product.
  6. + etch.
  7. Ring table address; key / outline / fin tests; fin palette address.
  8. EBR reads.
  9. Fabric copies.
  10. Colour index → ring palette address.
  11. EBR read.
  12. Copy.
  13. Copper / Ember.
  14. Copy.
  15. Compose.

  Then the conditioning stages 16-21.
- **EBR (18).**
  - ring table 1024 × 16 (`no_rw_check`; written in vblank only);
  - ring palette 512 × 32;
  - fin palette 256 × 32;
  - ground 256 × 32;
  - thresholds 512 × 8;
  - breath 256 × 32;
  - sine / V profile 512 × 16;
  - line buffer 2048 × 4;
  - exp2.
- **Contracts.**
  - The generated avid.
  - One latency, C_LAT 20, in every mode.
  - The blanking gate.
  - The HD HDMI conditioning, with the running-sum resync.
  - Virtual 1080-line coordinates (x in half virtual px, steps 2/3/4; SD shows the centre 1440 virtual px).
  - Colours in the hardware convention (U = Cr), palettes pre-scaled 16/13.
- **Verified (GHDL, 720p60, decimation 1).**
  - The default frame (Speed stopped, Melt 512, black input) is bit-exact with `imodel.py` on 100 % of pixels from
    column 8 on (99.92 % overall; the first 8 columns are filter warm-up). This needed the xorshift offset of the two
    warm-up frames.
  - The same at breath phase 0.45 (the sliver).
  - Camera and Osc renders checked by eye.
  - Motion: frames with the LFO preset to +0.5 s / +1.0 s vs the clip.

## Status
- **v0.1.0 built 2026-11-09 with router1**, all six configs on seed 1:
  `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh brazier`.
- **Fmax (post-route):**
  - HD Analog 85.06, HD HDMI 81.91, HD Dual 86.01 MHz;
  - SD Analog 85.90, SD HDMI 72.53, SD Dual 86.74 MHz (SD Fmin 27).
- **Resources.** 6724-6754 / 7680 LC (87.6-87.9 %), 18 / 32 EBR. iceunpack OK on all six. The packed config carries
  the labels.
- **Output.** `out/rev_b/ron/heirloom/brazier.vmprog`. **Not flashed.**
- **router2 stalls.** The first router2 build stalled on HD HDMI (overused = 3 frozen after 3000 iterations), so stay
  on router1. dupin shows 0 `CARRY I0==I1`. One LUT with a duplicated input (the 0.953 |t| subtraction) was removed
  by splitting it over two clocks.

## Deviations
- **The diamond is the clean model, not the still's distortion.**
  - The still's torn top (a green blob, a lavender lump at the top right, chunks shifted sideways) is drawn only as
    the general jitter and tears.
  - The violet "S" bands and the fine striations inside the cycles are not modelled.
  - The program's diamond is more regular and symmetric than the photo.
- **The seam.** The reversed colour index right of the centre (fitted from the left / right rings) leaves a visible
  vertical seam through the diamond's top and bottom (jagged by the jitter). The still's upper-right ring 2 does not
  follow the reversal; it was kept because the right half's pink outer edge and lower rims need it.
- **Fins.** The fins' leading edges are hard (softened only by the chroma box). The photo's rims deviate from the fit
  by about 8 px rms. The bottom 8-line capture border is not drawn.
- **The breath** is a keyframed table read from 2 fps frames, not a fitted law. The drop / rise phase is
  approximated by moving the diamond's centre down.
- **Resolutions.**
  - 720p matches 1080p.
  - SD shows the centre 4:3: the outermost fins at the left and right edges fall outside, and the diamond is
    complete.
  - Interlaced inputs draw both fields from the same virtual lines (line-doubled), as field_n is not available.
- **Speed.** The LFO steps per field, so at 50 Hz sources the cycle is 6.6 s instead of 5.5 s.

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 300 -> 512 (v0.1.1). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

- **Classification: bend.** K6 Etch pushes the diamond field D and the fin phase by camera (or Osc) luma; it never shows the camera picture itself.
- **Change (v0.1.2):** the per-field etch gain `c_gd` (etch² >> 12, 0 .. 255) is now `g + (g >> 2)` (0 .. 318, 9 bits), set in the sequencer state that already latched it. The pixel product `q5_ed` widened 12 -> 13 bits; D + etch still fits its 14-bit sum (max 12976) before the existing saturation, and the fin-phase add wraps as a phase as before. K6 default 1023 (TOML).
- **Render check:** `.heirloom_work/rb_brazier/k6b/k6b_cmp.png` (old vs new at K6 100 %, bear, 720p dec 4: the top-left crop, crescents bent further, no wrap).
- **Build:** router1, HD Analog seed 2 (seed 1 stalled the router, 600 s timeout), all others seed 1. HD worst 80.80 MHz (HD Analog 86.87, HD HDMI 82.45, HD Dual 80.80), LC 6765.

## v0.1.3: HW-captured defaults (2026-11-21)

Ron dialled the look in on hardware (v0.1.2), captured with `./capture_preset.sh --defaults`:
K1 Rings 733, K2 Fins 631, K3 Sweep 748, K4 Speed 196, K5 Size 855, K6 Etch 540 (S7-S11 and P12 Melt unchanged).
The vmprog was repacked from the v0.1.2 bitstreams (only the settings block differs, 194 bytes), so timing and seeds
are as in v0.1.2 (HD Analog seed 2). Presets are unchanged.

## v0.2.0: Ron's preview notes (2026-11-21)

Ron (hardware, v0.1.3): *"make k4 do the same thing but as a performance control rather than controlling speed of
animation"*

**K4 Speed → K4 Breath (a performance control).** One LFO phase L used to drive three things, and K4 now sets that
phase directly, so all three became manual. There is no automatic motion left in the program from K4.
- **The diamond's breath.** The 256-entry table of kx − 1, centre drop, wobble and jitter, scaled by Melt.
- **The fins' FM wave scroll.** θ = (y − 338)/570 − L.
- **The wobble phase.** sin(y/240 + 2L).

**The mapping.**
- K4 goes through the shared glide as a seventh channel (1/8 of the gap per field, Q3, ±2-count settle). Pot noise
  can't jitter it, and the phase moves in steps of 8/65536 of a cycle while it glides.
- The ±8 deadband at 512 is the still (phase 0, the photo).
- Beyond the deadband the phase is ±(|K4 − 512| − 8) × 65/65536 of a cycle: right = forward, left = backward.
- The ends reach ±0.5 cycle (one full cycle over the travel), so K4 = 0 and K4 = 1023 show the same frame.
- The old LFO step (speed², slots 15 / 16, the raw K4 read) is removed. Those two multiplier slots are spare.

**What the knob shows at Melt 512.** Centre heights are in virtual lines (515 = the still); right of centre is the
clip played forward, left of centre is the clip's rise played backward.

| K4 | Phase | Picture |
|---|---|---|
| 0 | −0.5 | the same frame as 1023 |
| 45 | −0.455 | kx 2.6, centre 950 |
| 141 | −0.36 | kx 1.7, centre 1000 (the lowest point) |
| 232 | −0.27 | centre 980 |
| 323 | −0.18 | centre 885 |
| 413 | −0.09 | the diamond has sunk to centre 760 |
| 512 ± 8 | 0 | the still |
| 701 | +0.18 | kx 1.12, starting to narrow |
| 883 | +0.36 | kx 1.9, wobble 50 px |
| 974 | +0.45 | kx 2.8: the wavy sliver |
| 1023 | +0.497 | kx 3.2: the sliver starting to drop (centre about 780) |

- **The fins.** The FM wave scrolls by up to ±285 lines, half its 570-line wavelength: down to the right, up to the
  left. The fins hook, stretch into slashes and flatten from the right, as in the clip.
- **Melt.** P12 still scales the breath (0 = no squeeze or drop, 1023 = twice the offsets). At Melt 0, K4 still
  scrolls the fins' wave.
- **Dead corner.** K4 shows nothing only when Melt = 0 and Sweep = 0 together. Speed had the same corner.

**Breath table 256 → 1024 entries** (`brazier.py`; `r_br_a` is now 10 bits, `c_lfo(15 downto 6)`).
- With 256 entries a slow turn of K4 moved the diamond in jumps: up to 19 lines per entry, an entry every 4 counts,
  through the drop.
- With 1024 entries one entry is about one knob count: at most 4.7 lines per count at Melt 512, 2.7 lines on the
  left half.
- Cost: the table went from 2 EBR to 8 (1024 × 4 each, no output mux), so the program now uses 24 / 32 EBR. LC is
  unchanged.
- `.heirloom_work/rb_brazier/imodel.py` was updated to the new index.

**Defaults and presets.**
- **K4 default 196 → 512** (the photo position). The captured 196 was a backward speed and is meaningless as a
  position: as a phase it would sit at −0.31 cycle, with the diamond sunk to about 985.
- The other HW-captured defaults are kept (K1 733, K2 631, K3 748, K5 855, K6 540, P12 512, switches).
- The K4 display range stays −100 .. 100.
- **Liquid:** K4 820 → 974 (the sliver, phase 0.45) with Melt 1023, so it still shows the liquid sliver.
- **Still Diamond** keeps K4 512, which now means the still phase rather than a stopped LFO. The other presets don't
  set K4.
- TOML description updated (109 bytes).

**Judgement calls.**
- **One cycle over the travel**, not several. The breath is one cycle long, so a single period shows every breath
  frame at the finest resolution.
- **Both directions kept.** Turning K4 left plays the rise backward and turning it right plays the squeeze; both
  meet at the drop.
- **K4 lags one field.** The phase uses last field's glided K4 (the glide's K4 channel runs after zc 20).

**Not changed.** These motions never depended on K4:
- the Osc lattice drift (Osc mode only);
- the per-field redraw of the jitter, tears and slips (xorshift).

**Resolutions.** The phase is resolution-independent, so SD, 720p and 1080p show the same picture as before. The
v0.1 caveats stand: SD shows the centre 4:3, and interlaced inputs are line-doubled. The old 50 Hz caveat (a 6.6 s
cycle) no longer applies.

**Build (2026-11-21).** router1, all six configs on **seed 1**:
`NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh brazier`

| Config | Fmax (MHz) | LC |
|---|---|---|
| HD Analog | 85.06 | 6749 |
| HD HDMI | 75.81 | 6758 |
| HD Dual | 76.23 | 6762 |
| SD Analog | 81.15 | 6751 |
| SD HDMI | 78.43 | 6744 |
| SD Dual | 74.70 | 6764 |

- **Resources.** 6744-6764 / 7680 LC (87.8-88.1 %), 24 / 32 EBR.
- **Checks.** iceunpack OK on all six; dupin shows 0 `CARRY I0==I1`. The packed config carries "Breath".
- **Seeds.** In the builder run, HD Analog no longer needed seed 2 (v0.1.2): seed 1 closed. The three HD bitstreams
  were then replaced by the skew re-seed below.
- **Backups.** The v0.1.3 vhd, toml and vmprog are in `.heirloom_work/rb_brazier/*_v013.*`.

**HD output skew re-seed (v0.2.0, 2026-11-21; HW pending).**
`.heirloom_work/skew_tools/screen.sh brazier` routed 110 hd_hdmi placements (router1 + router2 s1-60, 73 of them
timing-clean), plus 15 hd_analog and 12 hd_dual. The installed bitstreams are in `build/programs/ron/brazier/rev_b/`
and the repacked vmprog is `out/rev_b/ron/heirloom/brazier.vmprog`.

| Config | Builder seed (HSYNC / data) | Installed seed (HSYNC / data) | Fmax (MHz) |
|---|---|---|---|
| HD HDMI | router1 s1: **−0.62** / ≤ −2.07 (a negative HSYNC, known bad) | **router2 s7: +1.49 / ≤ −1.27** | 75.06 |
| HD Analog | router1 s1: +1.54 / ≤ **+0.72** | router1 s12: −0.61 / ≤ −0.92 | 82.84 |
| HD Dual | router1 s1: −0.90 / ≤ **−0.15** | router1 s2: −1.00 / ≤ −1.52 | 78.39 |

- **HD HDMI.** router2 s7 is the most positive placement in the +1.0..+2.3 window with every data bit ≤ −0.6. Its
  75.06 MHz is a fixed routed result, but the margin is thin.
- **HD Analog / HD Dual.** The builder seed's data reached past −0.6, so I took the placement with the largest data
  margin.
- **Spare.** HD HDMI router1 s43 (+1.00 / ≤ −0.83, 75.86 MHz):
  `.heirloom_work/rb_brazier/skew/brazier_v020_spare_hd_hdmi_router1_s43.vmprog`.
- **Replaced builder bins.** Kept as `.heirloom_work/rb_brazier/skew/*_replaced_*.bin`.
- **Seeds ≠ 1** (HD HDMI router2 s7, HD Analog router1 s12, HD Dual router1 s2). A full builder rebuild re-routes
  seed 1 and loses this fix: re-install with `.heirloom_work/skew_tools/install.sh brazier <router> <seed> <config>`,
  or rebuild with those seeds.
