# Tesseract — four-dimensional polytopes as crisp HD wireframe, turned through W, with stained-glass cells

**v0.1.0 built 2026-11-29 (router1, all six configs on seed 1), NOT flashed.** Tenbit 7, the long shot.
This is the third architecture. It forks bishop's HW-validated active-edge-list rasteriser, strips the head features,
and puts a vblank 4-D geometry engine in their place. Two earlier attempts (hardwired, then matrix-based, both with
anti-aliased glow strokes) came out at ~13,200 LC and did not fit. See "Cut / deviations".

## The machine
- **Per field (vblank zone).** One FSM (`p_geo`) with one 4-bit-digit serial multiplier and one restoring divider.
  It restarts at every vblank-zone edge, which also serves as its watchdog: a stuck engine is reset one field later.
  1. **Setup.** p4 = the K3 depth gain. size = 5440 + a K4² law. comp = 2^30 / (65536 + p4/2), which keeps the figure
     the same size at every Depth. Then ky = comp x size x the solid's scale, and kx / ky per axis in virtual-1080 units.
  2. **Matrix.** M = R_xw(P12) R_yz(K2) R_zw(97 s turn) R_xy(60 s turn), built as outer products of (c1, s1, c2, s2)
     and (c3, s3, c4, s4). The sines come from a subroutine: a quarter-wave ROM with interpolation, and one adder for
     phase + offset (the power-up phases start at an oblique view). The projection is folded in, giving 16 coefficients
     in block RAM: the X and Y rows scaled by kx and ky, the D row = 0.12 z + p4 w, and the W row kept for the depth cue.
  3. **Vertices** (<= 64, signed-byte {x, y, z, w} from a ROM). 16 multiply-accumulates into one accumulator; D clamped
     to >= 4097; F = 2^28 / D by the divider; X = X' F >> 14 and Y = -Y' F >> 14 (Q12.4 display px / field rows);
     depth in 6 bits.
  4. **Edges** (<= 128 vertex pairs from a ROM).
     - Sort by y; work out the first and last row and the flat flag.
     - The box in screen pixels, clamped to the screen.
     - Slope = (|dx| << 13) / dy, a 29-bit division.
     - x at the first row the walk loads, by a 16-step Horner shift-add. That row is the first cap row, or the top row of
       the screen when the edge starts above it, so a figure overflowing the top clips cleanly.
     - The depth class (near / far: the two ends' depths summed against the middle) and the two parity-class bits.
  At SD interlace (timing ID 0 / 8) the work is split: vertices in one field, edges in the next (30 Hz geometry).
- **Per line** (one line early, into the bank the display is not reading).
  - Bishop's walk visits every record. Each has a current_x DDA in block RAM (x += slope per row, reloaded on its
    first row), and the walk builds the active list. The bounds are compared with this row +- pady, a per-pass
    register, so the walk has no adders.
  - Then, per active edge, 8 preload clocks and a sweep of its stroke band [x(t - pady), x(t + pady + 1)] +- padx/2,
    one pixel a clock. The sweep is clamped to the edge's box and to the screen, and writes {depth class, line} into
    the detail bank.
  - Flat edges, and edges steeper than 1023 px a row, draw their box instead.
  - Each crossing edge XORs its 2-bit parity class into the toggle bank at ceil(current_x), on rows ymin .. ymax - 1.
  - Both banks are swept clear in the zone and cleared behind the beam.
- **Per pixel.**
  - The toggles XOR-accumulate along the line into a 2-bit cell state. Each class is an even subgraph of the solid, so
    the cells close with no seams.
  - The ground + tint constant for the cell is looked up one stage early. Glass = that constant + the camera. A line
    pixel replaces it with the line colour.
  - Output: [1 2 1] on Y, U and V, luma x 13/16, the blanking gate, one latency (C_LAT 8) in every mode, and a
    generated avid.
- **Stored.** 23 EBR: the edge records (6 x 128 words), current_x, the active list, two 2048 x 2 detail banks, two
  toggle banks, the coefficient RAM, the 64-vertex RAM, and the sin / vertex / edge ROMs.

## What it draws
At the defaults: a large tesseract (~85 % of the screen height) at an oblique 4-D angle on a near-black ground. Its
cells are filled as stained glass in rust, violet and teal (even-odd parity), under crisp 3-5 px edges (at 1080): near edges
(in W) amber, far ones cyan. Two slow autonomous turns (X-Y 60 s, Z-W 97 s) keep it rotating. P12 turns it through the
fourth dimension, so the inner cell swells, passes through the outer one and turns the figure inside out.

## Controls
| Control | What it does | Range |
|---|---|---|
| K1 Solid | Eight polytopes, all scaled to the same size: Tesseract (32 edges) / 5-Cell (10) / 16-Cell (24) / 24-Cell (96) / Duo 3x8 (48) / Duo 6x6 (72) / Torus (duoprism 8x8, 128 edges, the Clifford torus) / Nested (a tesseract inside a 16-cell, 56) | 8 zones, hysteresis except at the two ends (1023 = Nested, verified) |
| K2 Tumble | The Y-Z rotation angle | 0 .. 360 deg, the ends meet |
| K3 Depth | The 4-D viewing distance: far (nearly orthographic, cells overlapping) .. close (the far cell small, deep inside) | 0 .. 100 % |
| K4 Size | Figure scale: a small jewel .. overflowing the screen (clips cleanly at every edge) | 0 .. 100 % (default 620: ~85 % of the height) |
| K5 Line | Stroke half-width 1 .. 4 px at 1080, scaled to the mode | 0 .. 100 % |
| K6 Camera | The camera's luma (4-px box, x2 gain) added as a tinted ground under the lines, inside and outside the glass | 0 .. 100 % (default 100 %) |
| S7 Render | Wire (lines on the ground) / Glass (even-odd parity cells in three tints, lines on top) | default Glass |
| S8 Cue | Flat (one line colour; glass in one hue at three levels) / Depth (near edges amber, far cyan; glass rust / violet / teal) | default Depth |
| S9 Twin | Single / Mirror (the left half is rasterised and read mirrored about the centre: a bilateral two-fold figure) | default Single |
| S10 Palette | Vector (near-black ground) / Blueprint (saturated blue ground, pale lines, blue glass) | default Vector |
| S11 Source | Video (the camera) / Osc (slow concentric octagonal rings moving outward) | default Video |
| P12 4D Turn | The X-W rotation angle, as a position: the turn through the fourth dimension, with cells passing through each other | 0 .. 360 deg (default 300); 0 % and 100 % are the same figure |
All knobs glide 1/8 per field. The 8 presets are Hypercube, Inside Out, Clifford Torus, 24-Cell Glass, Blueprint,
Twin Duoprism, Bold Simplex and Nested Jewel.

## Video
- **Camera:** luma (Y >> 2) - 16, tapped one stage after the input, then a 4-px box and x K6.
- It is added to the ground everywhere under the lines: in Wire, and inside and outside the glass. The bear and the
  selfie are recognisable at 100 % (camera.png, cmp_final.png).
- The camera only tints, and never touches a coordinate or threshold, so it cannot shred the figure.
- **Osc** replaces the camera with slow octagonal rings around the screen centre, at full swing.

## Engine
- **Latency:** C_LAT 8 (the pixel path: bank read, parity, compose, [1 2 1], luma / gate).
- **Multiplier:** 16 x 18 digit-serial, 4 bits a clock. The partial product is registered, so a product takes nd + 1
  clocks.
- **Divider:** restoring, 1 bit a clock.
- **Geometry time per field:** about 4.7k clocks (Tesseract) to about 17k (Torus). HD vblank is ~99k and 720p ~49k.
  At SD the work is split over two fields, each <= ~9k against ~14k available.
- **Per-row cost:** walk (edges + 6) + 8 per active edge + the swept pixels. Against the line budget (HD 2,200 clocks)
  the model's worst row at the defaults is 2,044 (16-Cell) and 2,192 (Nested).
- **Fill:** 7,232–7,252 / 7,680 LC (94 %), 23 / 32 EBR.

## Resolution
- **The same picture** at SD, 720p and 1080p: virtual-1080 coordinates from the timing ID, with x scaled for 4:3 at SD.
  Each 1080i and SD field matches the model.
- **SD (NTSC / PAL):**
  - The geometry runs over two fields, so the figure updates at 30 Hz.
  - Strokes are 1 field row thick vertically (pady = 0), which is 2 lines on the line-doubled hardware.
  - The 858-clock line is tighter. The model shows 16-Cell and Nested, at roughly 1 pose in 8, with a row that runs out
    of time: the last edges on that row lose their stroke, and in Glass the fill can streak to the right on that one
    line. The 24-Cell is affected rarely, the other modes not at the defaults.
- **720p:** K5 has two weights instead of four.
- **HD:** no row overruns at the defaults. With K4 and K5 both near maximum, 16-Cell / Nested / Tesseract can overrun at
  some poses, with the same symptom.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI: NO placement inside the +1.0..+2.3 ns window with data <= -0.6 exists in router1 seeds 1-200 + router2 seeds 1-40 (239 routed, 191 timing-clean; router2 closes only 42-66 MHz here). The builder's router1 s1 (HSYNC +0.73 ns, data <= -0.84, 79.16 MHz) sits in the |hs| < ~0.7 danger zone where wildfire v0.1.4 showed horizontal lines on hardware, so **router1 seed 70** is installed: HSYNC +1.27 ns (in the window), data <= -0.42 ns (0.18 short of -0.6: the bauhaus / tartan trade, HSYNC weighted over data as the hardware record suggests), 80.66 MHz. Spare = the builder's router1 s1. HD Analog: router1 seed 15 (83.06 MHz; HDMI -1.37 / <= -1.59, analog -1.16 / <= -2.06) replaces s1 (data <= -0.27). HD Dual router1 s1 (-2.24 / <= -1.49) kept. A plain rebuild gives the builder's placements again: re-run .heirloom_work/skew_tools/install.sh tesseract router1 70 hd_hdmi and router1 15 hd_analog. If HD HDMI shows thin lines, try s1. Ranking: .tenbit_work/skew/tesseract_rank2.txt.
- Built 2026-11-29 with router1: `NEXTPNR_ROUTER="--router router1" ./build_set.sh tenbit tesseract` (via
  build_queue.sh). **All six configs passed on seed 1.**
- Post-route Fmax: HD Analog 80.68, HD HDMI 79.16, HD Dual 83.01, SD Analog 78.12, SD HDMI 80.77, SD Dual 78.64 MHz.
- iceunpack OK x6. The packed config carries the labels and presets. vmprog: out/rev_b/ron/tenbit/tesseract.vmprog.
- router2 gave 42–57 MHz on this netlist; router1 is required.
- **Model vs RTL (GHDL, black input):** 0 px on the geometry, fill and lines, with the RTL output 4 px right because of
  the generated avid. Checked at:
  - 720p: the default, K1 = 1023 (Nested), Duo 6x6, P12 0 and 1023, and K4 = K3 = 1023 (the top-clip test).
  - The 24-Cell via a sim-only forced-split copy. The sim's fake 8-line vblank is shorter than its ~9.8k-clock geometry;
    the real 720p vblank is ~49k.
  - 1080p, 1080i (both fields) and NTSC (both fields).
- **The camera / Osc ground layer** is not modelled exactly: about a 5 px horizontal offset and rounding against the
  model. It is a soft background.
- **Thin-line check** (model): 3 single-row runs >= 24 px over 17 cases x 4 times. All of them are two coincident
  horizontal edges overlapping at one pose (16-/24-Cell, P12 0).

## Cut / deviations (what the spec or prototype had that v0.1.0 lacks)
- **No glow.** The anti-aliased, glowing, soft-edged strokes with coverage at both ends, the radial ground glow and the
  13 s glow "breathing" are all gone. Strokes are crisp one-colour bands.
- **No stroke caps.** The depth cue is 1 bit per edge (near / far by the ends' summed depth), not graded brightness or
  weight along the edge.
- **A divider instead of a reciprocal ROM** (the spec suggested reciprocal ROM x multiply).
- **The line buffer is 2 bits per pixel** (line + depth class), not 8. There is no intensity, and overlapping strokes
  are last-writer-wins.
- **S9 Mirror is bilateral**, as the spec says (the left half mirrored). It is not the prototype's offset twin figure.
- **The camera / Osc box is 4 px** (the shell rule asks for 8 px plus slews). It only tints the ground, so there is
  nothing for it to shred.
- **The 16-Cell / Nested line budget at SD** can drop strokes on a row at some poses (above).
