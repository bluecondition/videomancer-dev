# CASCADE — coupled concentric circles

**Status: v2.1.2 was FINAL except presets — HW-verified 2026-10-10 (Ron: "good to finalize"),
HW-captured defaults.** Developed in `programs/ron/cascade_diag/` (separate-program_id
fork used for every hardware A/B; its SUMMARY.md has the full v1.8–v2.1 log).

## v2.2.1, 2027-01-01: named settings

- K4 Gradient has four named settings (Hard, 4 Steps, 8 Steps, Smooth) instead of a percentage; it starts on Smooth as before. The quarters of the knob and the presets are unchanged.
- At program load the firmware writes the start label as its number, not a knob position; the program takes the register that way until it first reads a position (4 or more).

Build (stock LZX flow on core 1.0.3, seed 9, 8 of 8): MHz HD Analog 84.75, SD Analog 73.21, HD HDMI 80.94, SD HDMI 81.40, HD Dual 78.62, SD Dual 80.71, HD Standalone 82.99, SD Standalone 83.72; HD HDMI HSYNC -0.09 ns. HD Analog 6535 cells, 18 block RAM.

## v2.2.0, 2026-12-31: approved changes of the published-set review

- Seed 9 (was 13): on core 1.0.3 seeds 13 to 15 hang on HD Standalone (the core's own sync_out_gen cells). Seed 9: HD Analog 86.2, HD HDMI 79.1, HD Dual 83.5, HD Standalone 88.0 MHz, and its HD HDMI HSYNC reading (-1.23 ns) is the closest to seed 13's (-1.65).
- **ring-jump.** The movement (`s_mvx`, `s_mvy`) and the innermost centre (`s_cxp`, `s_cyp`) are taken in `p_chain` when the chain starts (`s_chain_wt = 1 and ch_go4 = 1`), from this frame's new centre. They used to be taken at the vsync pulse, a frame late: the whole nest jumped along for one frame and snapped back. The 255 px clamp is gone (14-bit signed), so a big jump with Glide Off no longer leaves the nest displaced. 720p60, K1 one step with Glide Off: frame 0 to 1 differed by 461, now 25 (only the next ring moving).
- **extra-sync.** `s_vs_arm`, set by avid, cleared by the vsync edge it lets through: one motion step a picture on sources that repeat the sync.
- **centre-click.** K1 / K2 subtract the click's 14 counts outside it. The defaults moved with it (475 to 461, 575 to 589): same picture. K5's 8-count click is as it was.
- **fine-rings.** `C_QPROM` = round(65536 / whole-pixel spacing) and the line-start ring index is `(r0 * Q1) >> 16`, so the first pixels of a line agree with the rings (`C_FNROM`, its shift and one block RAM are gone). Every mark loads half a step (`+Q1/2` going out, `-Q1/2` going in; the off-screen seed is `(2d+1) * Q1/2`): no dark wedge beside the centre. The shading differs from 2.1.7 by up to half a step everywhere, d = 23, nowhere more than a quarter of the range.
- **video-mode-knobs.** Wave: `s_dep` (7 bits) = P12 x 108 / 70 / 52 >> 10 (1080 / 720 / SD) from the serial multiplier, `vd_du = (r12_key * s_dep) >> 9` in a stage of its own; same full depth. Width is no longer forced off in Video (sequencer slot 13).
- **camera-in-rings.** K6 `Camera`, start 0. Share = ring brightness x K6 in one stage, luma and chroma differences times the share in the next (the two former IO-align pad stages, so the latency is still 8). Rings mode reads the line undisplaced. Video mode takes share 1, so the picture there is exact.
- **presets.** Stay Dragged has its own centre; new: Moire, Uneven, Cut Glass. K1 / K2 are the review's values less the click. Eight presets, so there was no room for Init.
- Not touched by the speed rule: nothing here moves by itself.

HD Analog 6,513 LC, 18 block RAMs; seed 13: HD Analog 81.84, HD HDMI 85.03 MHz. Latency 8 (measured). Video mode and the camera in the rings are placement-sensitive on HD HDMI: look at the colours first.

Build (stock LZX flow on core 1.0.3, seed 9, 8 of 8): MHz HD Analog 86.16, SD Analog 79.72, HD HDMI 79.11, SD HDMI 82.72, HD Dual 83.46, SD Dual 80.62, HD Standalone 88.02, SD Standalone 85.37; HD HDMI HSYNC -1.23 ns.

## v2.1.6 — S7 Glide Off = no easing anywhere (2026-11-15)

Ron: with Glide off, nothing should glide, knobs or modulators. Off already
snapped the centre; K5 Width's always-on 1/8 ease (`s_k5f`, slot 18) now also
takes K5 straight (`k5 << 3`, Q3) when S7 is off, applied the same frame. The
ring chain's push / Catch-Up settle is the cascade itself and is unchanged.
Width's ease existed because pot noise shimmered the ring edges, so watch for
that with Glide off; a ±1-count hold (no delay) is the fix, not easing.

**Build (router1, seed 1, all 6 first try):** HD Analog 84.93 MHz, HD HDMI 81.98,
HD Dual 80.62, SD Analog 83.15, SD HDMI 76.23, SD Dual 83.10. 6070-6107 LC (79 %),
19 EBR. HD HDMI Video mode is placement-sensitive: A/B it on hardware.

## v2.1.5 — resolution scaling (2026-10-17, built, not flashed)

The rings now keep their size relative to the screen HEIGHT at 1080p, 720p and SD
(the baseline used fixed-pixel spacing: 1.5x wider at 720p, 2x at SD). 1080p is
**bit-identical** (GHDL render diff: 0 pixels of 2,073,600).
- **Spacing** follows 1/x-step of the virtual 1080-line canvas: the log-spacing
  floor is per mode (`s_lfmin` -704 / -667 / -640 = x1 / x0.67 / x0.5) and the knob
  part is clamped (`s_k3max`) so spacing stays >= 4 px. At 720p and SD the top
  ~6% / ~11% of K3 (with P12 at 0) sit on that 4-px floor.
- **y in x-pixel units**: the dy accumulator is Q8, stepped per FIELD line by the
  virtual y step / x step (480i 569, 480p 288, 576i 480, 576p 240, 1080i 512,
  1080p/720p 256 in Q8). The measured height uses the same units. This includes
  interlace and the SD 4:3 pixel aspect, so SD rings are round on a 4:3 screen
  (they were ~10% narrow). It replaces the field_n-toggle interlace detect, which
  HD inputs never trip (field_n is tied high), so 1080i on hardware no longer
  draws the rings 2x tall.
- **Field order fix**: the BOTTOM field (field_n = '0') now starts half a field
  step down. The old code offset field_n = '1', so SD fields were swapped (comb on
  every ring edge; static-SD row-difference correlation -0.86 before, +0.51 after).
- **720p ring cap**: 720p's 1650-clk line fits the span pass + E_LINE only for
  <= 100 modelled rings (15*(n+2) + 99). At fine spacings 126 rings overran it, a
  pre-existing 720p bug. Scaling made it easier to reach. 1080p is not affected.
  - Checked in sim at 720p, K3 900, P12 0, uniform rings. v2.1.4 tears every line
    (8-px spacing, 126 rings); v2.1.5 is clean (5 px, capped at 100).
- **Known, pre-existing (not fixed): left-edge strip at very fine spacings.**
  - E_LINE estimates the line-start ring index as r0*fnum, where fnum is the
    FRACTIONAL spacing. The rings use the floored integer spacing, and only 6
    correction steps follow.
  - So at small spacings and large r0, the first few dozen pixels of a line are
    one solid colour (until su_m wraps), and then the rings are exact.
    - Seen at 720p with 5-px spacing in hard mode.
    - At 1080p with K3 ~966 the same estimate is ~22 rings off at the left
      edge.
  - Because spacings are finer in pixels at SD and 720p, it starts a little
    lower on the K3 travel there.
  - A fix would build C_FNROM from the integer spacing.
- **S11 Video wave depth** scales too: Q1 depth, 4 shifted key terms (1080 L,
  720p ~2L/3, SD L/2).
- **SD ring budget (unchanged, a throughput limit)**: SD models at most 48 rings
  (858-clk line), 1080p up to 126. The outer field still draws rings to the
  screen edge in every mode. But at fine spacings the cascade wave at SD stops at
  48 rings: it reaches the corners only for a 1080p-equivalent spacing >= ~19 px
  (1080p: >= ~9 px). With P12 at 0 that is about K3 > ~770, or > ~970 at the
  default P12. Beyond ring 47 the rings move as one body.

**Build (router1, seed 1, all 6 configs first try):** HD Analog 83.10 MHz,
HD HDMI 84.38, HD Dual 82.34, SD Analog 81.91, SD HDMI 85.16, SD Dual 84.88.
6060-6099 LC (79%), 19 EBR. That is +83 LC on HD Analog: v2.1.4 built the
same way gives 6016 LC at 84.76 MHz. HD HDMI video is placement-sensitive (see below):
A/B Video mode on hardware before shipping.

## v2.1.2 — what changed since v1.7

- **Lean engine (~93–95 % LC, was 96.5–98.5 %).** Ablations showed that two LUT array
  multipliers were ~1060 LUT (14 % of the chip). The vblank 14×14 was merged into the
  engine's, and the engine's 15×15 became a **serial shift-add multiplier** (14 steps,
  product at T+16 through a next-operand register stage). The span engine was
  re-pipelined around it (phase 4 request, 5 stage/root, 6 marks, 7 nearest-edge/exit),
  E_LINE re-scheduled (99 clocks; two roots overlap the products), and the vblank
  sequencer issues one product at a time behind a registered `seq_go`. Every step was
  **bit-exact in sim vs the previous version**.
- **K1/K2:** ±0.625 W/H, so the centre goes at most ~12 % past each edge.
- **K4 Gradient:** 4 settings by knob quarter (hard / 4 steps / 8 steps / smooth). The old
  S9 Smooth folded in.
- **K5 Width:** exact band balance (thin white lines ← classic → thin black lines). Every
  even disc's radius moves by f·s, the slack comes from the narrowest band, and the
  outer field uses per-parity thresholds.
- **P12:** Zoom in Rings mode (log-spacing offset, up to ×8); Wave depth in Video mode
  (8 levels, up to 53 px, 64-tap line).
- **S9 Moiré:** XOR with a half-phase copy of the rings around the outer centre
  (`round(r/s)` parity, which changes only at half radii). Doubled rings at rest;
  per-pixel moiré arcs while the cascade drags.
- **Left-edge gradient fix:** the per-ring phase at x=0 is seeded from the edge band's
  own off-screen boundary (second root per line).
- **Glide** is 2× quicker (C_GSH 5).

**Control map (v2.1.2):** K1/K2 Center X/Y (±0.625 W/H) · K3 Period (spacing 4–2048 px) ·
K4 Gradient (hard / 4 / 8 steps / smooth) · K5 Width (centre = classic) · K6 — ·
S7 Glide · S8 Cascade (Uniform / Cascade) · S9 Moiré · S10 Catch-Up (Stay / Home) ·
S11 Output (Rings / Video) · P12 Zoom (Rings) / Wave (Video).
**Reproducible:** rebuilding from this source with router1 gives BIT-IDENTICAL bitstreams
(md5 match: HD HDMI seed 5, HD Analog seed 1).
HW-captured defaults: K1 475, K2 575, K3 764, K4 925 (smooth), K5 512, P12 610,
S7 on, S8 Cascade, S9 off, S10 Home, S11 Rings. Presets: 5 (placeholder values, not
HW-captured).

**Build: ROUTER1** (router2 can't close this netlist). Shipped seeds: HD Analog 1 (76.58),
HD HDMI **5** (88.07, HW-clean video), HD Dual 1 (83.54), SD 1/1/1. A plain builder run
retries from seed 1 and HD HDMI seed 1 fails, so rebuild per config with `make ...
SEED=<s> ROUTER="--router router1"`, install, and repack. **HD HDMI video is
placement-sensitive:** after ANY RTL change, A/B several HD HDMI layouts on hardware
in Video mode. SIMS: the line setup (99 clk) exceeds the stock image-tester's fake
64-clk hblank, so sim with the 280-hblank copy in `.cascade_diag_work/vit_hb`.
Backups: v1.7 main = `out/rev_b/ron/_diag/cascade_v1.7_main.vmprog` + `.cascade_diag_work/v17_main_source/`.

---

## v1.7 — Tier-1 finalization (no look change)

- Ring luma in studio range **64..942** (was 0..1023 — 0/1023 are the BT.656/1120
  sync-word codes): `64 + 4k − k/2 − k/16`, in the existing output stage, latency 6.
- **Blanking gate in BOTH modes** (Rings mode used to emit the last pixel's key
  through every hblank).
- The dead multi-ring smooth fade (old S11 Smooth: `ph_acc`, Q decode/multiply,
  line seed) is removed; its sequencer and E_LINE slots are kept as no-ops, so
  engine timing is unchanged.
- K5/K6 "Spare" are removed from the TOML. The controls are now K1–K4, S7–S11
  and P12.

### HD HDMI Video mode is a PLACEMENT LOTTERY — read before rebuilding

The Video path RTL is byte-identical across these builds, and every layout
passes timing, but on hardware:

| HD HDMI layout | Fmax | Video on HW |
|---|---|---|
| router1 seed 1 | 83.17 MHz | strong GREEN |
| router2 seed 1 | 78.41 MHz | faint green tinge |
| **router2 seed 2** | **79.07 MHz** | **CLEAN (shipped)** |
| router2 seed 3 / 4 | 77.10 / 76.58 MHz | not tried |

Shipped seeds (router2): HD Analog **2** (80.92), HD HDMI **2** (79.07),
HD Dual 1 (76.39), SD 1/1/1 (77.47 / 74.47 / 71.93). 96.6 % LC, 6 EBR.
The verified bitstream set is in `.cascade_diag_work/release_v17/`, and
`out/rev_b/ron/cascade.vmprog` was packed from exactly those files. Rebuilding HD HDMI from this source (router2,
`SEED=2`) reproduces the verified bitstream **bit-for-bit** (same md5).
**A plain `./build_programs.sh ron cascade` lands HD HDMI on seed 1 (green).**
After any RTL change, A/B HD HDMI seeds on hardware in Video mode. **Never
use router1 here** — the best Fmax gave the worst picture. Don't trust the
"pad the 30-bit EBR word to 32" fix either: yosys strips constant pad lanes
(`removing const-0 lane`), so it changes nothing but placement.

v1.6 backup: `out/rev_b/ron/_diag/cascade_v1.6_shipped.vmprog`, with its
source in `.cascade_diag_work/v16_source/`.

## Control map (v1.7, historical -- see v2.1.2 below)

| Phys | Control | |
|---|---|---|
| K1/K2 | Center X/Y | bipolar ±2 W/H, detent = frame centre |
| K3 | Period | ring spacing 4..2048 px (exp) |
| K4 | Gradient | classic hard at 0, then 2..64 gray steps within each ring |
| S7 | Glide | one-pole slew on the centre (drives the cascade) |
| S8 | Cascade | Uniform / Cascade |
| S9 | Ramp | Steps (K4) / Smooth (per-ring ramp) |
| S10 | Catch-Up | Stay / Home |
| S11 | Output | Rings / Video (the rings refract the input) |
| P12 | Wave | refraction depth, 4 zones (Video only) |

---

*History below (v0.2–v1.6). The v1.0 header that described a saturation
mod is obsolete: the mod was dropped in v1.4.*

## (old title) HYPNOS CASCADE — coupled concentric circles (v1.0: 96/48 discs, adaptive ring count, Catch-Up actually centres, S11 = video saturation mod)

Concentric black/white circles that **push each other**. Move the centre (K1/K2)
and the innermost circle leads; each outer ring holds still until the one inside
closes its slack, then is shoved rigidly outward — a wave of motion travelling
outward ring-by-ring **through a 96-ring chain at HD (48 at SD)** (the outer
field follows as one body once the last modelled ring is pushed). The rings are
hard-coupled and **never overlap** — a band of the opposite colour always
survives — and every edge is an **exact integer circle**. When you stop, they
either glide home concentric (**Catch-Up = Home**) or freeze in the dragged nest
(**Stay**).

A dedicated fork of **Hypnos** (v0.3 of the main program is untouched).

## v0.9 — the whole screen cascades, and Catch-Up lands

Two user reports, plus one defect found while fixing them.

### 1. Catch-Up now actually centres

The settle pull was `d + floor(-d/8)`, which is `d - ceil(d/8)`: exact for
`d > 0`, but for `-7 <= d <= -1` `ceil(d/8)` is **0**, so it was a **no-op**.
And the sign is not symmetric in practice — dragging the centre right/down
makes every ring lag *left/up*, i.e. `d` **negative** — so the common case
froze each ring up to 7 px off its parent and stopped. That is cumulative down
the chain: ring 23 settled **161 px** off centre while ring 0 (pinned to the
glided centre) sat exactly right, which is what "the centre circle isn't lined
up with the other rings" looks like.

Fixed by pulling the step's *magnitude* down by `ceil(|d|/8)`, rounding away
from zero on both sides, so every ring lands on exactly 0 from any drag
direction. Verified against a bit-exact model of the chain (`chain_settle.py`
method: seed the per-ring steps, iterate the real octagon/rotate arithmetic,
read the fixed point) — old: `(-7,-5)` per ring from a left/up seed; new:
`(0,0)` from all four quadrants.

**Catch-Up is a WAVE, so its duration scales with the ring count.** Ring *k*
can only close once the one inside it has, which costs ~7 frames per ring at
`C_SET = 3`. Measured in the chain model at spacing 30: 168 frames (2.8 s) at
24 rings, but **672 frames (11.2 s) at 96**. Quadrupling the rings quadruples
the glide home, which would read as broken. `C_SET` dropped 3 → 2 (pull
`ceil(|d|/4)` per frame) to put 96 rings back at 294 frames (4.9 s), the same
few-seconds character v0.8 had. `C_SET = 1` would be 105 frames (1.8 s) —
snappier than v0.8 — if that reads better on hardware.

**RTL-verified**: a 160-frame NTSC ÷1 run (SD config, 48 rings, `C_SET = 2`,
Glide off so the centre jumps once and the chain lags fully) settles to an
*exact* bullseye — centre-row edge gaps all exactly 30 px (the spacing), 59
across the centre disc, edges at 0/30/…/330 | 389/419/…/689 → centre 359.5
against `cx` = 360. v0.8 would have frozen every ring 7 px off its parent.

**126 is the verifiable ceiling** (raised from 96, 2026-08-02, "all the way
to the edges at high period"): hardware allows 142 (15·N+56 ≤ 2200) but the
÷1 sim line is only 1984 clk → N ≤ 128, and 127 is the widest count the
7-bit ring-index signals can hold with their C_NR sentinel — so 126 (even,
for mark parity). Corners (1102 px) covered at spacing ≥ 9 px, was ≥ 12.
Catch-Up cost: the settle wave is ~3 frames/ring at C_SET = 2, so home from
a full drag is now ~384 frames (6.4 s), was 294 (4.9 s); C_SET = 1 would
roughly halve it if that reads too slow.

### 2. Ring count 24 → 126 (HD) / 48 (SD)

**Ring count is a throughput question, never a fit one.** Measured LC across a
sweep at fixed everything else:

| C_NR | 24 | 48 | 64 | 96 | 110 |
|---|---|---|---|---|---|
| LC | 7080 | 7108 | 7091 | 7091 | 7056 |
| EBR | 4 | 4 | 4 | 4 | 4 |

Flat, because the chain scan, the span pass and the pixel path are all
serialized or constant-cost and the offsets live in EBR. The real bound is the
per-line pass — E_SPAN (15 slots/ring, launched at the active rise, spilling
into hblank via `l_pend`) + E_LINE (46) — which must be back in `E_IDLE`
before the **next** active rise or that line's pass never launches:

> `15*C_NR + 56 <= clocks_per_line`

| | prog_clk | clk/line | max rings |
|---|---|---|---|
| HD | 74.25 MHz | 2200 | 142 |
| SD | 13.5 MHz | 858 | 53 |

**SD is 858 clocks, not 1716** — `prog_clk` is `i_vid_dec_clk`, the 13.5 MHz
decoder pixel clock (`GEN_DIRECT_PROG_CLK`); the 27 MHz PLL feeds the *encoder*
only and the 27 MHz build constraint is pure margin. (An earlier note claiming
1716 was wrong and cost a wasted pass at 96 rings on SD.)

Chose **96 / 48** for margin (HD 1496/2200, SD 776/858). What it buys: the nest
reaches the HD screen corners for any spacing ≥ 12 px instead of ≥ 46 px, so
the cascade wave travels the whole picture rather than a disc in the middle.

Chain words stay 15-bit — `|e[k]|` is bounded by the **centre's own travel**
(~10.2k worst case at W = 4095), never by `k*A`, so the 640 px slack cap does
not have to scale with the ring count. Index words are 7-bit (`t_kl` is mod
128), so `C_NR <= 126` is the hard ceiling.

### 3. The radius clamp was inverting the screen (pre-existing)

Ring *k*'s radius is `(k+1)*spacing`, clamped at `C_RCL` = 4095. At coarse
spacings every ring past `C_RCL/spacing` **piles up at the same radius** and
they all write their edge mark to the **same line-buffer cell**. The cell holds
one mark, so the pile collapses to a single toggle and `pile-1` marks vanish —
and when that count is odd the mark parity **inverts for the rest of the line**:
a hard vertical seam with everything beyond it colour-flipped. It hits **54 %**
of the Period range (whenever the pile edge lands on screen, i.e. HD with the
centre knob in its outer ~18 %). Present in v0.8 at 24 rings over 40 % of the
Period range; going to 96 would have widened that to 62 %.

Fixed by making the modelled count **adaptive**: a running radius in the chain
scan finds the largest **even** count whose outermost ring still fits under
`C_RCL`, and the outer field seams onto *that* ring instead of ring `C_NR-1`
(`s_nreff`, `s_racc`, `s_ocap`). No ring is ever clamped, so the parity is
exact — and the per-line span cost now scales with the spacing rather than with
`C_NR` (default Period spends 26 rings, not 96). Cost: ~63 LC.

## v4.1 — 24 discs, ~87 % slack (octagon clamp)  *(historical — see v0.9 above for the current ring count)*

Per user request: 24 modelled discs, and rings should nearly TOUCH before
yielding — the minimum edge-to-edge gap at the push point is now **~12 % of
the ring spacing** (v3: 41 %; the first v4 misread the request and shrank the
slack instead — lesson recorded).  That much slack overlaps rings on diagonal
drags with a per-axis box clamp, so the chain clamp is an **OCTAGON**
(per-axis ±A plus 45°-rotated ±A·√2, A ≈ 0.875·spacing, computed per frame as
pure shift-adds; the coupling scan is fully serialized through one shared
step/clamp unit, 14 vblank phases per ring, with the clamp bound
pre-registered — single-cycle versions of both the slack decode and the clamp
cone were the critical path).  A 640-px slack cap keeps offsets inside the
15-bit chain words.  24 discs did not fit the v3 architecture (per-ring
comparators cost ~60 LC each; 24 rings × 8 engine slots = 208 clks > every
hblank), so:

- **Render — 1bpp mark line buffer.** The span engine writes each disc's two
  scanline edges as single-bit **marks** (one EBR bank per line, double-banked);
  the pixel path is ONE running-parity XOR over the marks. Strict nesting
  (guaranteed by the chain clamp) makes edge-count parity equal the innermost
  disc's parity (C_NR even). Discs overhanging the left screen edge toggle a
  line-start init bit; off-right edges are simply dropped; the displayed bank
  is cleared 2 px behind the read; a vblank pass wipes both banks. Only disc
  23 keeps equality toggles — its exact in/out is the handoff to the outer
  tracker. Disc count is now nearly free: pixel-path cost is constant.
- **Engine runs a line early.** The span pass for line N runs during line
  N−1's ACTIVE video (chain RAM, shared multiply, sqrt units are all idle
  then — only the adds-only tracker runs per pixel). ~210 clks fit even SD's
  720-clk active line. The tracker line-seed (E_LINE, now ~50 clks) stays in
  the hblank. Frame startup: vblank chain E_CLEAR → E_SPAN → E_LINE.
- **Outer field** (rings past the nest): unchanged v3 incremental r² band
  tracker, seamed exactly onto the last modelled disc.
- **Timing fixes for 74.25 MHz**: E_LINE bracket corrections retimed to 2
  slots each (compare signs registered before the update — kills a 29-bit
  carry → enable-cone path), and the per-pixel tracker no longer maintains
  the 12-bit ring index: crossings toggle a 1-bit **parity flop** (t_p); the
  full index lives only in the hblank seed. Without these, no seed passed.


## v1.6 — clean left edge (wave fade-in)

The wave's left-edge smear (line-start reads wrapping onto the previous
line's tail, ≤18 px) is gone: displacement is clamped to the pixels this
line has produced (`disp ≤ vd_px − 1`, a 5-bit saturating counter), so the
wave FADES IN over the first ~18 columns and reads never cross the line
start. Worst case is now a subtle stretch of the line's own first pixels —
an edge clamp — instead of foreign content. Depth-0 passthrough verified
bit-exact over the FULL frame including the edge.

## v1.5 — video path re-timed onto ring mode's sync taps (HDMI green fix — **HW-CONFIRMED**)

v1.4 on hd_hdmi hardware showed green hue + noise lines in Video mode at
every Wave depth — with the device confirmed running v1.4 ("Ripple Glass"
visible) and every layer verified (RTL + interlaced sims, the delay line
netlist simulated gate-level against a reference model 0/799, icetime on
the shipped bins). The one structural difference from every HW-validated
build was the video mode's DEEPER sync tap (15 vs 6). v1.5 removes the
difference: the refraction is now a ONE-SIDED push (read 1+disp back,
disp 0..18 — a constant displacement term is an invisible whole-picture
shift, so it looks identical to ±9 centred), which lands the video
pipeline at exactly C_LATENCY = 6, so BOTH modes share the ring mode's
proven taps and the mode switch changes data only. Depth-0 passthrough
re-verified bit-exact at the shared tap.

## v1.4 — saturation mod removed; Video mode = pure refraction

Once the refraction landed the user dropped the saturation mod ("we don't
need it anymore"). S11 Video now passes the picture through **bit-exactly**
at Wave = 0 (verified: zero differing pixels outside the ≤19 px left-edge
wrap) and P12 bends it. The multiplies, gain derivation and clamps are gone
(~140 LC back). The right-edge tail freeze found during this pass is fixed:
writes continue C_VB+2 cycles past line end repeating the held last pixel,
which also turns the left-edge wrap into a clean edge-clamp. The whole
sat-mod saga (proc-amp %, blanking gate, prominence ladder 25→50→full,
quarter-x steps) is retained below for the record.

## v1.3 — P12 Wave: ring refraction of the incoming video

In S11 Video mode, P12 bends the picture: the ring field horizontally
displaces WHERE the video is sampled, so each ring is a glass ripple and the
cascade drags the ripples through the image. Vertical detail snakes along the
rings; the saturation mod rides on top. `d = (key−128) >> zone`, clamped ±9,
via a 32-tap BRAM delay line (2 EBR, active-pixel-gated writes so line starts
wrap onto the previous line's tail — a soft ≤19 px left-edge smear — instead
of processing blanking garbage into a coloured stripe). Depth 0 realigns
**pixel-exactly** (sync tap C_VB+5 = 15, found by measurement, ±1-cycle
theory was wrong twice). Hard rings shear in slices; S9 Smooth gives true
waves.

**Paying for it (was 102 % LC):** sat gain quantised to ¼× steps
(`A = (key+16)/32`, 0..8, endpoints/grey still exact — 9 levels is under the
saturation JND), chroma recentre `u−512` rewired as a free MSB invert,
wave depth as shift zones instead of a multiply, 32-tap line instead of 256.
Result 7575/7680 = 98.6 %.

## v1.0 — S11 Video: the rings saturate the incoming picture

S11 no longer picks Stepped/Smooth shading (that was the multi-ring fade, and
the user asked for the switch back — K5/K6 are still free if it is wanted
again). It now selects **Video: Saturate**: the rendered ring field, whatever
K4/S9 have made of it, scales the input's **chroma about neutral** —

| field | saturation |
|---|---|
| black | **0x — fully decoloured** |
| mid-grey | **unchanged** (1.0x) |
| white | **2x** |

(±25 % was HW-approved but subtle; ±50 % still read as weak. Multiplicative
saturation only shows on already-coloured pixels — near-grey source pixels
stay near-grey at any gain, and vivid ones clip — so the endpoints must be
EXTREME to be prominent. 0..2x is the full physical range.)

The user's "25 / 50 / 75 %" is the **proc-amp reading, where 50 % is normal** —
NOT a fraction of the source. Reading it as 0.25x..0.75x caps the picture at
three-quarters saturation, so the whole image looks washed out and can never
be boosted; that shipped once and was rejected on hardware. Grey must be a
true no-op.

Luma is passed through untouched, so the circles are never drawn — you only
see the picture breathing between washed-out and vivid as the cascade moves
through it. Every ring look still applies: hard rings give a two-level
25/75 split, K4 steps give banded saturation, S9 Smooth gives a continuous
sweep.

Costs **one 11×8 multiply per chroma component**: `m = (key+2)/4`
(0..64, exact at black/grey/white) and `c' = (c·m)/32`. Folding the whole
gain into `m` means no separate `c/2` term and no carried copy of `c`, which
paid for the clamp that boost needs (1.25 × 512 = 640 overflows). The input is
realigned to the field through a **BRAM delay line** (2 EBR, RAM 4 → 6)
rather than 4 ranks of flops — at 93 % LC the flops had nowhere to go.
Latency 6 → 7.

**Sim-verified**: 74.8 % and 125.1 % of source at the field's black/white
endpoints, neutral grey in gives ONE colour out (no invented chroma), luma
passthrough within 1 LSB and hue shift under 0.4 deg mean — a pure saturation
change. Measure boost with a source that has headroom: a fully-saturated test
image clips at the gamut and reads 112 % instead of 125 %, which looks like an
RTL error and is not one.

**Fit is now 98.9 % LC** (7582–7601 / 7680) — all six still close on the
builder's own seeds, but there is no room left for another feature without
reclaiming base LC first.

| Config | Fmax | margin | seed |
|---|---|---|---|
| HD Analog | 75.85 MHz | +2.2 % | 1 |
| HD HDMI | 76.92 MHz | +3.6 % | 1 |
| HD Dual | 75.83 MHz | +2.1 % | 3 |
| SD Analog | 77.15 MHz | — | 1 |
| SD HDMI | 77.68 MHz | — | 1 |
| SD Dual | 67.47 MHz | — | 1 |

**HD Analog and HD Dual are at ~2.2 %, under this program's 2.7 % rule.** Far
better than the 0.2 % build that showed rough ring edges on hardware, but if
edge roughness or noise lines reappear, seed-sweep those two first.

**Trap paid for here:** `resize(SIGNED, 10)` keeps the sign bit and drops bit
9, so every chroma result above 511 folded back down (896 → 384) and the
screen came out a saturated GREEN. Slice `v(9 downto 0)` when the value is
provably in range; do not `resize` a signed down to its exact unsigned width.

## v0.2–v0.4 — K4 GRADIENT width + S11 Shading (Stepped/Smooth)

The marks now carry an enter/leave **direction bit** (the EBR banks' free
second bit), so the pixel path counts the TRUE ring index k (5-bit, mod 32;
line-start index seeded by the engine's overhang count; the outer tracker
keeps a matching mod-32 counter).  In **Stepped** mode EVERY
RING carries its own ramp-in/ramp-out (dark at both edges, bright
mid-ring): a second 16-bit phase runs at ring period (Q1 = 2^16/spacing
per radial pixel) and is **RE-ANCHORED TO ZERO AT EVERY TRUE DISC EDGE**
via the mark buffer, so each ring's shading is welded to its own moving
edges and cascades with them.  K4 sets the FINENESS: zone 0 = the classic
hard black/white, zones 1–6 = the ramp quantized to **2 / 4 / 8 / 16 / 32
/ 64 gray steps within each ring** (top bits of the ramp, bit-replicated
to exact 0..255).  Timing subtleties: the mark data trails the crossing
detect by one cycle, so the crossing direction is REGISTERED and applied
together with the mark gate (one fewer output delay reg keeps latency 6);
a mark landing exactly at x=0 is invisible to the pixel path, so the
engine flags it (m0_done) and the line seed snaps to 0.  Known mid-drag
artifact: between edges the ramp advances by single-centre radius, so
scanlines near a dragged ring's tangent hold-then-snap (horizontal
streaks); exact when concentric/settled.  **S11 Smooth** = a continuous ramp fading evenly
black↔white over the K4 width: a 16-bit PHASE accumulates ±Q =
2^16/(2w·spacing) at every integer-radius crossing and its top bits fold
straight into luma — a per-pixel-smooth radial gradient with zero per-pixel
multiplies, anchored at the outer centre (exact in Uniform and settled
states; during an active drag it glides with the chain rather than
squishing per ring — per-disc smooth distance is not computable on this
chip).  S9 Invert applies to both.

The machinery that made Smooth affordable also REPLACED the outer-field
renderer: an integer-RADIUS tracker (the r² bracket tracker at spacing 1 —
its taps degenerate to +4/0/+2 and 17-bit arithmetic) detects every radial
pixel crossing; `r mod spacing` and ring-index counters ride the same
crossings.  The 28-bit r²-bracket tracker, its candidate arms and the
squared-bracket line seed are GONE (the line seed is now a linear ±s
ladder), and the disc-23 hit comparators fell out too (the crossing counter
itself knows "outside all discs").  Leanest cascade build yet: **88 % LC**.
Funded by dropping E_SPAN to ONE sqrt unit (15-slot ring cadence, ~370 clks
during the previous line's active video — the line-early scheme had the
budget).

**Verified pixel-exact** against an integer-exact Python model — 0
mismatching pixels in nine scenarios (uniform bullseye, concentric nest,
dragged nest, per-ring stepped ramps at 16/64 steps concentric + 64 steps
dragged, 2/32-ring smooth fades, smooth fade on a dragged nest) at 480×270
sim raster.

## Per-circle gradient — moved to `nacre`

The natural next step for this program ("each ring's gradient should squeeze
and swell with the ring it sits in, measured against the circle nested
inside it") does **not fit here**: the knot engine it needs measures ~4350
LC, and a v0.9 cascade carrying it synthesised to **11454 / 7680 LC (149 %)**
even after dropping to 16 rings. It now lives in `programs/ron/nacre/`
(work in progress). This file is unchanged v0.8 behaviour.

The design study for it is in this directory and is worth keeping:
`percircle_int2.py` (the validated integer model), `shading_compare.png`,
`shading_settled.png`, `shading_percircle.png`, `percircle_lin.png`.

### The blanking-interval bug (three hardware rounds to find)

S11 Video showed rail-to-rail green/magenta garbage + noisy sheared lines on
hardware while ring mode was pixel-perfect — and every verifiable layer
passed: GHDL progressive AND 1080i5994 interlaced sims bit-clean, the exact
multiply/clamp expressions synthesised through ghdl+yosys and exhaustively
equivalence-tested on the netlist (34,816 vectors, 0 errors), icetime
sign-off PASSED on all three HD bins. The fault was in the one place no sim
checks: **the blanking interval**. The video pipeline free-runs, so outside
avid it emitted PROCESSED blanking data — input blanking chroma 0 scaled by
0.75 → 128 sitting where the encoder's per-line colour reference lives.
Corrupt that reference and every ACTIVE pixel decodes wrong (whole-screen
colour garbage, unstable lines) even though each one leaves the FPGA
bit-correct. Ring mode never hit it because its chroma is a constant 512;
the gain-1.0 diagnostic didn't either because 0 in → 0 out reproduced the
input's own blanking. Fix: in Video mode, gate y/u/v to 64/512/512 whenever
delayed avid = '0' — make blanking look exactly like the proven ring mode.

**Rule for every future video-processing program: what you emit during
blanking is part of the interface.** Sims only score the active region;
neutral-gate your outputs outside avid.

### Two config traps this cost a hardware round

**`program_type` must be `processing`, not `synthesis`.** The docs define
synthesis as "generates output without input", and the host uses the byte at
program_config.bin offset 7916 (0 = processing, 1 = synthesis). Cascade was
born a pure generator and still declared `synthesis`, so no input video was
routed to it — chroma sat at **code 0, which is not neutral but saturated
GREEN**, and the ring field scaled it into green/tan rings instead of
modulating a picture. Any program that reads `data_in.y/u/v` in ANY mode must
declare `processing`.

**The packer silently reuses a stale `program_config.bin`.** It is generated
from the TOML by `tools/toml-converter/toml_to_config_binary.py`, NOT by the
packer, and the packer will happily package an old one — so new labels never
reach the hardware while everything reports "Validation PASSED". Symptom: the
switch on the unit still shows its previous name. Fix: delete
`build/programs/<v>/<p>/{,rev_b/}program_config.bin`, regenerate, repack, and
grep the binary for the new strings before believing it.

## Control map (v1.3-era, historical — K5/K6 now removed)

| Phys | Control | Range / detent |
|---|---|---|
| K1 | **Center X** | bipolar ±2 W, detent = frame centre |
| K2 | **Center Y** | bipolar ±2 H, detent = frame centre |
| K3 | **Period** | ring density (exp), spacing 4..2048 px |
| S7 | **Glide** | one-pole slew on the centre (drives the cascade) + K5 Width ease; Off = none (v2.1.6). Default ON |
| S8 | **Cascade** | Uniform (classic bullseye) / Cascade (sequential push). Default ON |
| S9 | **Ramp** | Steps (K4 fineness, classic hard at 0) / Smooth (full-res per-ring ramp, K4 ignored — the soft gradient cascades with the rings). Invert is gone (v0.8) |
| S10 | **Catch-Up** | Stay (freeze dragged) / Home (glide back concentric). Default ON |
| K4 | **Gradient** | fineness: classic / 2..64 steps within each ring. Default classic |
| S11 | **Output** | Rings (generator, as always) / **Video**: the incoming picture, colour untouched, REFRACTED by the rings (P12 Wave). Default Rings |
| P12 | **Wave** | refraction depth: the ring field horizontally displaces the video like glass ripples (S11 Video only). Off at bottom; 3 zones up to ±9 px. Slider per the primary-control rule |
| K5, K6 | **spare** | |

## Simulator notes (cost hours — read before simming)

- **THE SIM PICKS AN HD CORE CONFIG FOR HD VIDEO MODES.** `--video-mode`
  selects the config, so the default `1080p2997` elaborates an **HD** package
  → `C_ENABLE_HD` true → **96 rings**, not 48. Combine that with
  `--decimation 2` (line = 960 + 64 = 1024) and the span pass needs 1496 —
  **starved**, and it renders as blank alternate lines plus horizontal seams
  that look exactly like an RTL bug. It is not one. Cost me six bisect sims.
  Budget check before every run — `15*C_NR + 56 <= W/decimation + 64`:

  | raster | line | 26 rings | 48 | 68 | 96 |
  |---|---|---|---|---|---|
  | 1080p ÷1 | 1984 | ok | ok | ok | ok |
  | 1080p ÷2 | 1024 | ok | ok | **starved** | **starved** |
  | 1080p ÷4 | 544 | ok | **starved** | **starved** | **starved** |
  | ntsc ÷1 | 784 | ok | ok (8 clk spare) | **starved** | **starved** |

  So: **HD ring counts can only be simmed at `--decimation 1`.** `--video-mode
  ntsc --decimation 1` is the honest SD test (720 active, 784 line — tighter
  than real hardware's 858) and it also exercises the hblank spill.
  The adaptive count helps here: at coarse Periods `s_nreff` is small, so
  `--decimation 4` is fine at the default Period and starves at fine ones.
- **Catch-Up needs hundreds of frames.** ~7 frames per ring at `C_SET = 3`,
  ~3.5 at `C_SET = 2` — 294 frames to reach concentric at 96 rings. A
  30-frame warmup captures a still-dragged nest; that is the model working,
  not a settle bug. Verify the settle on the **SD** config (48 rings, 148
  frames) where a full run is affordable.

- **TOML defaults apply in sim.** S7/S8/S10 default ON; a "clean" scenario
  must explicitly `--set toggle_switch_7=0` etc., or the glide/settle
  dynamics contaminate the capture (settle's floor-shift walks each ring
  −1 px/frame once the centre is still).
- The sim raster is `video-mode / decimation` (default 1080p/4 = **480×270**),
  NOT the input image size; frame 1 publishes with unmeasured W/H defaults
  (720/480) — a bit-exact model must replay that transient.
- v4+ needs **no tool hblank patch** at decimation ≤ 4: E_LINE (50 clks) fits
  the fixed 64-clk sim hblank and E_SPAN (~370 clks) runs during active.
  Deeper decimation starves E_SPAN.
- The tool renders **BT.601 studio range**: png = round((Y10−64)·255/876),
  clipped.  0/255 endpoints survive, mid-grays do NOT (85 → 81, 170 → 180):
  exact-compare models must apply this mapping.
- K4 also defaults non-zero via the TOML — set `rotary_potentiometer_4=0`
  for hard-mode scenarios.

## Fit / timing

**~7.14k LC (93 %), 4 EBR** (chain x/y + 2 mark banks). All six configs pass
**icetime sign-off STA** (never trust the build's pre-route estimate).  An
early HW test showed rough ring edges + occasional full-width noise lines;
that build's hd_analog margin was only 0.2 % — since then seeds are chosen
for ≥ 2.7 % margin on every HD config as the suspected fix:

**v0.9 routed results** (7117–7148 LC = 93 %, 4 EBR, all six PASS):

| Config | Fmax (routed) | margin | seed |
|---|---|---|---|
| HD Analog | 79.25 MHz | +6.7 % | 4 (swept) |
| HD HDMI | 78.10 MHz | +5.2 % | 5 (swept) |
| HD Dual | 78.49 MHz | +5.7 % | 5 |
| SD Analog | 78.64 MHz (Fmin 27) | — | 1 |
| SD HDMI | 73.07 MHz (Fmin 27) | — | 1 |
| SD Dual | 79.05 MHz (Fmin 27) | — | 1 |

**HD Analog is seed-fragile: only 1 of 10 seeds passes** (seed 4 at 79.25;
the other nine land 62.9–73.8). The builder reported its last retry — seed 6
at **64.31 MHz** — as "✓ Completed", which is the best-effort trap: always
read the Fmax, never the tick. hd_hdmi's own run passed at 74.62 (+0.5 %,
under the 2.7 % rule) and was swept to seed 5. Both icepacked in and
repacked (`casc_sweep.sh`).

v0.8 numbers, for comparison: HD 78.6/78.0/80.2, SD 59.4/76.1/74.6.

Shipped `out/rev_b/ron/cascade.vmprog` (program v0.9; presets: Gradient
Waves = S11 Smooth, Velvet Rings = S9 Smooth) repacked from these six
bitstreams, validation PASSED. (v0.8 HD seeds were swept manually — the
builder's own run best-efforted hd_analog at 70.6 — then icepacked into
the build tree and repacked.)  (Packer caveat: it will happily pack with a MISSING
config bitstream — count 6 .bins before shipping.)  Timing lessons this round: the vblank SEQUENCER never
executes slot 0 (schedule nothing there); the single-slot spacing decode
(negate+ROM+barrel) and an un-preregistered one-hot multiplier operand were
the hd_hdmi critical paths — both now pipelined across free slots. **HW-iterating** (margin fix + octagon slack + gradient awaiting a
hardware pass; if edge roughness survives these margins, report the output
video mode). A plain rebuild may land failing HD seeds; reseed with the
scratchpad `sweep_cfg.sh`.

## Community port — fit for the stock SDK (v2.1.4, 2026-10-15)

- The stock LZX SDK builds 8 configs, and its SD Standalone core is ~600 LC
  larger than HD. v2.1.3 packed to 8047/7680 LC on SD Standalone, so it did not
  fit (SD Dual 7609, HD Dual 7570).
- Now 6714 / 6260 / 6268 (SD Standalone / SD Dual / HD Dual).
  - router1 builds all 8 configs on seeds 1 and 2.
  - Own HD timing:
    - seed 1: 86.8 / 84.7 / 82.1 MHz;
    - seed 2: 84.3 / 79.8 / 86.0 MHz.
  - 19 EBR (20 on the Dual configs).
- Every change is bit-exact against v2.1.3: same y/u/v while avid is high, same
  syncs, same latency (8). The sequencer, chain, span engine and line seed run
  on exactly the same clock schedule as before, except that the r_L root starts
  one clock earlier inside E_LINE (it is read 15 clocks later).
- Packed LC on SD Standalone after each step (stock SDK, `nextpnr --pack-only`):

  | Step | Change | SD Standalone |
  |---|---|---|
  | 0 | v2.1.3 reference | 8047 |
  | 1 | `no_rw_check` on all 5 RAMs | 7870 (−177) |
  | 2 | decode tables in EBR + one shared glide datapath | 7345 (−525) |
  | 3 | shift-form sqrt + one shared radicand adder | 7111 (−234) |
  | 4 | adder merges and bit tests (list below) | 6742 (−369) |
  | 5 | timing fix: pre-registered `s - 4` clamp bound | 6732 |
  | 6 | chain start `2*s` written as a shift (router1 livelock guard) | 6714 |

### What changed

1. **`no_rw_check` on `ram_ex`, `ram_ey`, `lb0`, `lb1` and `s_vd`.** yosys no
   longer emulates read-before-write (`emulate_transparency` count is 0).
   - No consumed read can hit the address written in the same clock:
     - **`s_vd`** reads 2..55 entries behind the write pointer.
     - **The line buffers.** The display bank is cleared 2 px behind the read.
       Mark writes go to the other bank. E_CLEAR runs in vertical blanking.
     - **The chain RAM.** The scan's own write collision at phase 13 is never
       latched. The vsync-pulse write to address 0 lands while nothing latches
       a read.
2. **Per-frame decode tables in EBR (+13 EBR, 19/32 in total).** The tables were
   generated from a bit-exact model of the old arithmetic (`cascade_tools/genrom.py`).
   - s_lf is always in [-704, -129], so `s_lf(9:0)` indexes the tables
     directly.
   - **`C_SPROM` holds the spacing.** It replaces the 2nd C_MANT ROM, the
     `-lf` negate and the spacing barrel shifter.
   - **`C_QPROM` holds Q1.** It replaces the `2^(16-sft)` decoder and the
     slot-12 product. The slot-12 multiplier request stays as a dummy, so the
     sequencer's cycle timing is unchanged.
   - **`C_FNROM` holds fnum.**
   - **`sft` is now `(not lf(9:6)) + 3`.**
   - **`C_SLROM` maps s_eff to the octagon slack A and C.** This replaces the
     araw/acap/clamp/min/shift-add chain. s_eff ≥ 1024 always gives
     640/905.
   - Checked exhaustively in GHDL against the original VHDL arithmetic
     (`cascade_tools/romcheck`, 0 bad over all reachable lf and s_eff).
3. **One centre-glide datapath** for x (slot 19) and y (slot 18), with operands
   muxed by the slot parity. It behaves the same as two copies, even if a
   serrated vsync restarts the sequencer between the two slots.
4. **Integer sqrt in shift form.**
   - The radicand shifts out 2 bits per step into a 15-bit remainder, so each
     step is a 17-bit compare instead of a 27-bit in-place one.
   - It takes the same 14 steps and gives the same root and remainder.
     Checked in Python against the old algorithm on 300k inputs, every square
     and all edge cases.
   - The three sqrt loads (E_SPAN `m_p`, E_LINE `m_p + dx0'^2`, E_LINE
     `m_p + dy'^2`) share one 27-bit adder. dy'^2 is captured at slot 17. This
     replaces `le_r0sq` and its three 27-bit adders.
5. **Adder merges and bit tests** (−369 LC in total):
   - `ph1_acc ± Q1`, `sp_rq = R ± |delta|`, the chain's `qdx ± qdy` and
     `pu ± pv`, and the E_LINE correction step (`d ± s`, `t_k ± 1`): each is now
     one add/sub with carry-in instead of two adders and a mux.
   - The chain's settle `d - ceil(d/4)` / `d - floor(d/4)` is now one adder:
     `d + not(d>>2) + c`.
   - `sp_rr` reuses its 13-bit sum (bit 12 = past C_RCL).
   - The K1/K2 detent (`|k-512| < 14`) is a bit test on the knob, and `k-512`
     is a bit flip.
   - Catch-Up's `|mv| < 2`, the E_SPAN `<= 0` / `> 0` edge tests, and the
     raster `> 16` / `> 8` thresholds are bit tests.
   - The first-line dy seeds (`-cy (+1)`) are `not(cy) + c`, and p_acc's two
     dyb adders share one. `2*dx0'+1` is a concatenation.
6. **Timing fix.** `s - 4` is pre-registered at slot 14. The slot-11 clamp
   `dabs + 4 > s` is now `dabs > s - 4`. Before this, an add and a compare fed
   the s_dabs enable, and that was the own-HD HDMI critical path (70.3 MHz on
   seed 1).

7. **No same-net operand pairs.** The chain start `s + s` is now
   `shift_left(s, 1)`.
   - `tools/dupin.py` reports 0 `CARRY I0==I1` and 0 duplicate-input LUTs on
     the synthesized netlist, in all 8 configs.
   - The intermediate step-5 netlist was already clean on SD Standalone,
     because yosys had turned that `x + x` into a shift itself. Writing it as a
     shift makes this hold by construction.

### Exactness caveats (reachable-state arguments, not visible to the GHDL proof)
- **Chain settle adder.** The one-adder form differs from v2.1.3 only for
  d in [32765, 32767], where v2.1.3's 16-bit `d+3` wraps. Here |d| is bounded by
  twice the ring-offset range, which is well under 2^14.
- **First-line dy seeds.** The `not(cy) + c` form differs only at cy = -8192.
  s_cy stays within [-2560, 4606].
- **`no_rw_check`.** This relies on real video timing: a vertical blank of at
  least ~6k clocks HD / ~2.4k SD after vsync. The proof's GHDL model ignores the
  attribute.

### Proof (GHDL side by side against the staged v2.1.3, 0 mismatches)

All runs use `cascade_tools/run_eq.sh`, which is `run_equiv2.sh` plus `EQ_CFG`
(the core config package) and `EQ_TPLF`. They cover both ring counts:
`sd_standalone` (C_NR 48) and `hd_hdmi` (C_NR 126).

| Config | Raster (H_ACT/H_TOTAL x V_TOTAL) | Stimulus | Frames | Clocks compared |
|---|---|---|---|---|
| SD | 320/403 x 201 | standard | 128 | 10,368,384 |
| HD | 320/403 x 201 (per-line pass overruns the line: l_pend, vblank work spills into active) | standard | 128 | 10,368,384 |
| SD | 720/863 x 201 | standard | 40 | 6,938,520 |
| HD | 1920/2203 x 201 | standard | 24 | 10,627,272 |
| SD | 320/863 x 201 | knobs held 8 frames, all 32 switch combos, Catch-Up active | 256 | 44,406,528 |
| SD | 320/863 x 201 | K5 alternating 0/1023 | 64 | 11,101,632 |
| HD | 640/2203 x 201 | K5 alternating 0/1023, held 4 frames | 48 | 21,254,544 |
| SD | 320/863 x 201 | K5 held at 0 for 120 frames, then 1023 (the band clamp binds) | 200 | 34,692,600 |

- **Mutations** (one changed line each, run against the reference).
  - Caught:
    - Q1 table LSB flipped;
    - glide W/H swapped;
    - sqrt trial `01` → `10`;
    - settle carry-in;
    - `ph1_acc` carry-in;
    - `sp_rr` limit bit;
    - correction step not updating `t_k`;
    - slack-table A bit 9;
    - radicand adder operand;
    - p_acc dy step;
    - `sp_rq` carry-in;
    - `s - 4` → `s - 3` (with K5 held at 0);
    - chain-start `2*s` → `s`.
  - Not caught:
    - Swapping the correction step's ±1 is an equivalent mutant. Only the
      parity of `t_k` reaches the picture, and +1/−1 have the same parity.
    - The `sp_wr1 = 0` term of `wr1 <= 0` needs a right disc edge exactly at
      x = 0. That is a pure Boolean identity.
- **Exhaustive table check.** `cascade_tools/romcheck` compares every reachable
  s_lf (576 values) and s_eff (0..2048) against the original VHDL arithmetic:
  0 bad.

- **Stock build:** seed 1 builds all 8 configs (seed 2 also). Own HD 86.8 / 84.7 / 82.1 MHz (analog / HDMI / dual).
- **HW-validated 2026-10-15** (Ron: "looks fine"). Originally flagged for checking: general look in all modes (no_rw_check on five RAMs and the new EBR tables can't be checked in sim).
