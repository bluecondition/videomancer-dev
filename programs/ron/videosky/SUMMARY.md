# VideoSky — the picture cut into a copper line-screen

Lifted out of **Penrose**, whose "Video Sky" switch engraved the incoming
video into the sky behind the impossible staircase. That was eight lines of
code (`penrose.vhd` stage C2): horizontal rules at a fixed 8-pixel pitch,
each rule's thickness set by the top three bits of the inverted luma, drawn
in ink on paper. Dark video → fat rule → the paper reads dark. It is the
oldest reproduction trick there is — a mezzotint line screen.

VideoSky keeps that kernel exactly (K4=0, P12=0, Waver=0, Pitch 480 = 8 px
reproduces it verbatim — the "Penrose Sky" preset, also the power-on default) and builds a whole instrument around it.
Streaming: no frame memory, no warm-up; every control lands on the next frame.

**P12 "Relief"** (headline): a softened luma is added to the screen's *phase* before
the thickness compare, so the rules **bow around** the image instead of merely
fattening — bank-note engraving, *Unknown Pleasures*. At 0 the screen is dead
flat (Penrose's sky). At max the luma swings the phase through ~4 line periods
and the field becomes pure topography. Pair with **S10 Width = Fixed** and
Relief is the *only* thing shaping the picture — constant-weight rules, all
form carried by displacement.

## v1.2.0, 2026-12-31 (Ron's answer: a seventh Scheme, Inks)

* **Inks** (K6, last position): the picture is parted into cyan, magenta and yellow (1 - R, 1 - G, 1 - B) and printed with three sets
  of rules, each as heavy as the picture needs that ink. Cyan runs on P, magenta on Q (90 degrees), yellow on R (45 degrees between
  them). The three pitches are equal, so no two screens beat: P + Q is 1.41 times R.
  Colour differences (`p_r1`, `p_r2`): R - Y, B - Y, Y - G x2.5 as shift-adds, u read as Cr and v as Cb (the hardware's order); they
  join the contrast-stretched luma in R3. The eight overprints are a small table in `p_r9` (paper 826, black 90), authored
  standard and swapped at the compose like the other schemes. Flat test colours come out right from afar: (200,60,40) reads
  (222,8,8), (40,160,220) reads (21,141,210).
* **The second pair of screens** (R, S = P, Q turned by 45 degrees): the vblank sequencer runs twice (`s_diag`), first with
  Angle + 128 for R and S, then as before for P and Q. Four more accumulators.
* **The other controls in Inks**: Contrast spans 1.0x to 2.9x (three inks on top of each other close the shadows). Relief is half
  as deep: where the bend cancels a screen's own pitch one ink floods a patch, and three screens have three such places.
  Cross prints black on the fourth angle (S) and takes half of its weight off the three inks. Fixed prints an ink at
  one weight (twice the usual, at most 208 of 256) where its tone is 96 or more. Invert is the negative (the overprint index complemented).
  Tint keeps the overprints' brightness and takes the source's chroma. Drift moves all four screens.
* **Chroma of Inks passes [1 2 1]/4** (R11, R12): thin saturated lines are sharper than 4:2:2 carries, and full chroma swings
  from pixel to pixel are what brought bars on HD HDMI elsewhere. The other schemes pass unfiltered. Latency 8 -> 12.
* K6 has seven even steps (below 147, 293, 439, 586, 732, 878); presets moved to the new positions of their schemes: Bank Note 853,
  Cyanotype 682, Woodcut 171, Topography 512.
* The six old schemes are bit for bit v1.1.0 (cmpb.py d = 0.00: power-up, every preset and mixed switches at 1080p30; power-up,
  Woodcut and Topography at 720p60; those and Copper Plate at 480i).
* The sign of 4.5 Cb and of the x1.5 step is no longer added to itself (`p_r1`, `f_sx`): seed 1 hung in the router on it.
* 5822 cells, 3 RAM, HD Analog 79.9 MHz (seed 1), 82.1 (seed 2). LZX's latency check passes at 12.

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 79.85, SD Analog 80.57, HD HDMI 83.84, SD HDMI 87.86, HD Dual 87.64, SD Dual 83.51, HD Standalone 79.85, SD Standalone 85.85; HD HDMI HSYNC -1.22 ns.

## v1.1.0, 2026-12-31 (approved changes of the published-set review)

* **stray-hairlines** (`f_lim`, stage R6): a rule thinner than half a sample is dropped, thicker ones are at least one sample wide, the
  paper between rules likewise, and nearly full tones close to solid. One sample = the larger of the per-pixel and per-line phase advance of
  the running mode, rounded up (`s_advp`, `s_advq`), so it holds at every resolution. Width = Fixed keeps at least one sample, so the plate
  never blanks. Tone now reaches 0 and 255 (the luma clamp was 16..1008). The stage took the place of the spare output register: latency
  is still 8. Cos and sin are carried with 1.0 = 1024 exact, so Angle 0 at Pitch 480 is exactly 8 lines.
* **relief-speckle** (`p_soft`): Relief no longer uses the contrast-stretched pixel but a soft copy: blocks of 4 pixels (SD 2), a running
  average down the picture (1/8 a line at 1080p, 1/4 at 720p / 1080i / 480p, 1/2 at 480i / 576i) in one 512 x 16 block RAM, then 4 blocks wide with
  straight runs between blocks; about 16 px x 8 lines at 1080p, the same share elsewhere. It lags about 19 px right and 8 lines down, which does
  not show. The run is reloaded from column 0 in every blanking; the field's first line starts the average afresh. Used everywhere, also
  with Width = Modulated (the proposal said the default gets calmer too). Depth = slider x contrast gain, so the bend per grey step is as before and
  Contrast still works with Width = Fixed; it no longer clips, so very bright and dark areas keep bending.
  no_rw_check on `r_soft`: the write follows the read of the same column by 5 clocks, when the read address has moved on.
  Camera grain on a still scene (720p60): power-up 164 -> 50 a frame, Bank Note 91 -> 19, Topography 125 -> 50.
* **cross-hidden** (R5): with Cross on the first weight grows at 3/8 of the pace above tone 96 and the second starts at tone 64 and catches
  up: black is two open sets of 60 % each. Copper Plate and Woodcut have lighter, woven blacks. Woodcut's Ink went from 660 to 480: with
  its heavy ink the light areas were nearly as dark as the new blacks and the picture was lost.
* **corner-pivot**: the plate's phases are set each field from an origin (`s_orgp`, `s_orgq`) so that the middle of the screen keeps its
  phase: Pitch zooms and Angle turns around it. Angle comes from a 256-entry quarter sine in block RAM: all 1024 positions count (every
  fourth did). Pitch and Angle ignore one count of noise at rest; a larger move opens them for 16 fields in which every count counts.
  All per-field products now run through one serial shift-add (`s_mlp`, `s_mlq`), 95 clocks in vertical blanking.
* **same-speed**: Drift steps 4 / 5 / 8 / 10 by the timing ID (`s_rk`): one period in 32 fields at 1080p30 as before, in 64 at 60 Hz.
* **knob-bottom**: K6 raw 0..5 is the label index only until the knob or a preset has sent a position (`s_k6_live`).
* **init-preset**: Init first, all twelve controls in every preset.
* 4443 cells, 3 RAM, HD Analog 85.1 MHz (seeds 1 and 2). Latency unchanged (8).
* The fixed point is 3 lines off the middle on a 480-line SD source (the line step counts on 486 lines).

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 85.11, SD Analog 85.21, HD HDMI 82.73, SD HDMI 83.47, HD Dual 85.70, SD Dual 86.28, HD Standalone 88.43, SD Standalone 83.79; HD HDMI HSYNC -2.32 ns.

## v1.0.2 (2026-10-17) — resolution scaling (built, not flashed)

The screen phase stepped per PIXEL and per FIELD LINE, so the rule pitch was
fixed in pixels: 1.5x too coarse at 720p (relative to screen height) and at
SD both coarser and 2:1 tall (field lines, field_n is tied high on hardware so
the interlace detect never fired). Now the per-frame resolve scales the steps
to **virtual 1080-line units** from the timing ID (`registers_in(8)`): per
pixel `dpx*sx`, `-dpy*sx` (sx = 1 / 1.5 / 2 at 1080 / 720p / SD, shift-add),
per field line `dpy*sy`, `dpx*sy` (sy = 1 / 1.5 / 4.44 at 1080p / 720p /
480i, a 12-state serial shift-add in vblank; the sequencer is now 64 states).
Pitch, waver, cross and relief keep their size relative to screen height;
SD is a 4:3 window of the same plate.
* **Thin rules**: off 1080p, a rule at least as heavy as the 1080p per-sample
  phase advance (so whole at 1080p) is floored at this mode's per-sample
  advance (max of the per-pixel and per-line steps, capped at half a period),
  so SD/720p samples cannot step over it. At SD a rule is therefore at least
  one field line; bright areas read a little darker than at 1080p. Floors are
  0 at 1080p.
* 1080p render bit-identical (0 px); latency unchanged (8). The bottom-field
  half step (field_n = '0', inert on hardware) is now half a virtual field step.

Build (`./build_programs.sh ron videosky`, router2, **seed 1 on all 6
configs**), 3920–3939/7680 LC (51%, +~800: the serial multiply, the floor
terms), 0 EBR: HD Analog 85.30, HD HDMI 84.37, HD Dual 84.20; SD Analog 86.04,
SD HDMI 77.68, SD Dual 80.01 MHz.

## Controls

K1 Ink (bias on the whole tone ramp, ±256) · K2 Contrast (1.0×–4.9× about
mid-grey) · K3 Pitch (continuous, linear in *frequency*: period ~128 px →
~4 px at 1080p; scales with screen height) · K4 Angle (continuous 0–360°) · K5 Waver (the burin wandering in the
hand: sine-of-Q wobble along the rule, ~4 line-spacings per period) ·
K6 Scheme (Parchment / Gallery / Night / Blueprint / Cyanotype / Copper / Inks) ·
S7 Cross (second field down the Q axis in the darker tones, both fields held at
60 % in black — how a real engraver builds shadow) · S8 Invert ·
S9 Tint (ink AND paper take the source's own chroma — the print takes the
colour of what it cuts; the paper carries it visibly, dark ink alone clips to
black) · S10 Width (Fixed / Modulated; fixed weight floored at 8 so Ink can
never blank the plate) · S11 Drift (rules crawl, one period per 32 frames at 30 Hz, the same speed in every format).

## Architecture

12-stage streaming pipeline, `C_LATENCY = 12`. One line of block averages and the angle
table in block RAM (3 EBR), three small pixel-rate multiplies.

- **Continuous pitch and angle from an accumulator pair.** Penrose tested
  `v_count mod 8`, so the screen was locked horizontal at a power-of-two
  spacing. Here the screen coordinate is fixed-point (8 fractional bits, phase
  unit 256 = one line period): **P** steps by `dpx` per pixel and `dpy` per
  line, where `(dpx,dpy) = pitch·(sin,cos)` resolved once per frame. Lines are
  the level sets of P, so *any* angle at *any* spacing costs the same two adds
  per pixel and no multiply. **Q** is P rotated 90° (`dqx=-dpy, dqy=dpx`) and
  pays for itself twice: it is the crosshatch field **and** the waver argument.
  cos drives the per-*line* step so angle 0 gives Penrose's horizontal rules.
- **24-bit accumulators, wrap-safe for free.** A 24-bit wrap is a multiple of
  2^16, so the phase byte `acc(15 downto 8)` is continuous across the wrap —
  the width costs nothing and needs no reset logic.
- **Only the low 8 bits matter.** `(phase + wob + rel) mod 256` is all the
  compare needs, so the 8-bit phase byte carries everything the wide
  accumulator had — the displacement adds stay 12-bit.
- **(until v1.1.0) One shared multiplier for the frame resolve.** `step·cos` and `step·sin`
  go through a single registered 9×8 multiply, split-operand
  (`step = sh·256 + sl`) across vblank cycles, so no wide combinational
  product ever lands on a vsync-latched register — *the ziffern trap: those
  paths are still STA-timed even though they only fire once a frame.*
- Interlace detected by field-parity toggle; the BOTTOM field (`field_n='0'`)
  starts half a line step down so the two fields interleave instead of
  printing the same rules.

## Hardware contracts (v1.0.0, 2026-10-06)

The July v0.1 predated four CLAUDE.md contracts; v1.0 applies them all:

- **Blanking gate** — output forced to neutral (64/512/512) whenever the
  stage-aligned avid is low; v0.1 printed paper colour through blanking.
- **Generated palette U/V-swapped at the compose** (the hardware swaps U/V);
  palette constants stay authored in readable BT.601. The Tint chroma is a
  dry path and is not swapped.
- **Saw-active vsync guard** — Drift's increment and the interlace detect act
  on the first vsync edge after active video only (analog vsync serrates).
- **Interlace half-step on the bottom field** (`field_n='0'`), not the top.
- **Scheme decode treats values below 7 as a label index until the knob has moved** (the firmware
  loads a labelled default as its raw index).

## Status

v0.1 (2026-07-16): all 6 configs routed on **seed 1**, no retries:

| Config | Fmax | LCs |
|---|---|---|
| HD Analog | 98.6 MHz | 3130 |
| SD Analog | 98.6 MHz | 3125 |
| HD HDMI | 88.2 MHz | 3126 |
| SD HDMI | 82.0 MHz | 3126 |
| HD Dual | 95.7 MHz | 3124 |
| SD Dual | 96.8 MHz | 3129 |

v1.0.0 (2026-10-06): all 6 configs routed on **seed 1**, no retries:

| Config | Fmax | LCs | Seed |
|---|---|---|---|
| HD Analog | 91.5 MHz | 3136 | 1 |
| SD Analog | 88.8 MHz | 3115 | 1 |
| HD HDMI | 86.9 MHz | 3118 | 1 |
| SD HDMI | 82.4 MHz | 3112 | 1 |
| HD Dual | 84.3 MHz | 3130 | 1 |
| SD Dual | 84.8 MHz | 3115 | 1 |


Full clock everywhere (74.25 MHz required for HD). Packaged.

**v1.0.0 FINAL, HW-VALIDATED — flashed and signed off by Ron 2026-10-06**
("I think Videosky can be finalized"). Power-on defaults captured from the device 2026-10-06 (Ink 517, Contrast 534,
Pitch 343, Angle 376, Waver 618, Relief 864; Parchment, all switches at their
labelled defaults). Presets are still hand-written; capture from the device
with `./capture_preset.sh` when looks are dialled in.
