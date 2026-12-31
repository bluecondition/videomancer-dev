# Drape — capture a scanline and drape it like fabric

## What it does
Processing effect. The picture passes through untouched down to the **Split** row. That row is captured, and every row below it replays the captured line: a perspective fan (or back-and-forth pleats) that leans, sways and fades to black. **Freeze** holds the captured line so Split can move while the held line keeps draping.

## How it works
- The rows next to the split are averaged into three inferred 2048×10 BRAM line buffers (Y/U/V, 15 EBR). The buffers are initialised to neutral black, so they can never show green.
- **Chroma:** the encoder tells Cb from Cr by counting from hsync, but U/V labels follow active video, and the hsync→active-video parity can differ between the captured row and a display row. Each drape pixel keeps its own source U/V pair, and U/V are **swapped on rows whose parity differs from the captured row's**. Two earlier attempts failed on hardware: v1.1 never swapped (green/magenta cast), and v1.2 forced the parity on a single chroma read, which mixed Cb/Cr from different pixels (dark lines at colour edges). A Python model of the core's 4:2:2 chain confirmed the swap scheme is never worse than passthrough at colour edges. **Sim caveat:** the image sim has no 4:2:2 stage and can't show any of this. Judge drape colour on hardware.
- Each drape row reads the buffer back at `src = base + (x − centre)·s`:
  - **Fan:** `s = 1/(1 + e/256)` from a 13-step serial divider that runs in each hblank (the Fade and Onset products use the same loop). Columns become straight lines converging on a vanishing point.
  - **Pleat:** s is a triangle wave in e (+1 → −1 → +1). Columns fan out, pinch, flip and return.
- Depth `e = eased(dy past Stretch) × gain(Spread)`. The gain has a 64 floor, a 1.5× linear slope, and a 13× steeper slope above 50%.
- `base = centre + lean × depth`, where lean = Twist + Sway (a downward-travelling sine), so one multiply serves both. Reads that go past the picture edges reflect back in.
- **Blur** is a one-pole IIR applied when the line is captured (so it is in source space and widens with the fan). Each channel is a one-pole filter; the ~25 px group delay is compensated in `base`.
- Rows count active lines only: a row advances when active video ends, resets at vsync, and the frame height is taken from the active-line count. Per-row values are recomputed in each hblank (~75 clocks) and sampled once per pixel.
- **Hardware contracts:**
  - Neutral blanking gate on every output path.
  - Fixed 10-clock latency in all modes.
  - The sway phase only advances once per field (guarded against serrated vsync).
  - Split is deadbanded and loaded once per field.

## Controls
- **K1 Split:** capture row, spanning the full picture height.
- **K2 Stretch:** where the fan begins, as a fraction of the distance from the split to the bottom. Every knob position does something.
- **K3 Fade:** fade length past Stretch (4 rows, growing with every count to no fade at 1008 and above).
- **K4 Twist:** lean, centred at 50%, up to ±0.5 px per row.
- **K5 Onset:** 0 = the fan starts with a kink at Stretch; turning it up eases the fan in over as many as 512 rows, with every count.
- **K6 Sway:** travelling-wave sway; amplitude and speed both rise with the knob. The bottom 1/16 of travel is still (the default is 0, and only the Wind preset moves).
- **S7 Blur:** soft captured line.
- **S8 Shape:** Fan / Pleat.
- **S9 Freeze:** hold the captured line. This is only visible when the source moves at the split row; otherwise live and held look the same.
- **S10 Hang:** Down / Up. Up drapes from the split to the top of the picture, over the live picture below.
- **S11 Bypass:** latency-matched passthrough.
- **P12 Spread:** fan strength (headline control). 100% runs a Fan drape into its vanishing point (s ≈ 1/64) and gives ~8 pleats in Pleat.

## Presets
Init (= power-up), Long Drape, Short Tail, Top Clip, Horizon, Pleats, Wind (Sway), Tilt (Twist)

## History
- **v1.4.0, 2026-12-31** (approved changes from the published-set review):
  - **K5 Onset, K3 Fade glide.** One 256×16 slope table (1/64 per row, a knot every 8 counts, 8 reads averaged = straight line between knots; "slope reader" in the per-frame part), products made serially on the divider's 16-clock loop (R4/R5) instead of two parallel multipliers. Fade's default 615 and both ends give exactly the old slopes; Fade runs out to "no fade" from 864 to 1008. Change against K5 = 640 over 700..1023: old 0, 0, 15, 15, 27, 27, 27, 34, 34; new 13, 18, 23, 25, 29, 31, 33, 34, 34. Presets' K3/K5 moved to where the new curve gives their old slope (K3 900/850 → 841, 700 → 667, 250 → 234; K5 600 → 615, 500 → 501, 300 → 298).
  - **Calmer streaks.** The last 8 virtual rows (1080p) or 16 (720p, 1080i, SD) before the split plus the split row are averaged into the line buffer: first row raw, each next one a quarter step (read at s3c, `sa_*` difference, `sb_*` write four clocks later). The store is kept in the parity of the latest row: `row_swap_r` now swaps at s4b for the average and the drape alike. Change per frame on a still picture with grain, almost all drape: 20.4 → 10.9 (720p), 19.2 → 10.6 (1080p). Freeze is taken once per field so a frozen line is a finished average. Blur's filter holds outside the line (its last pixels no longer mix with black); its compensation is 25 px because it is read 2 clocks later.
  - **S10 Hang Down/Up.** R1 changes sign, Stretch scales the rows above the split, the rows just after the split are averaged; the drape shows the previous field's line.
  - **Init preset** = power-up; the old hard-kinked "Default" is gone.
  - 720p lean depth is computed (half rows × 341/1024) instead of counted, because Up needs it backwards.
  - `no_rw_check` on s_ram_y/u/v: on captured rows the write follows the read of the same pixel by four clocks, drape rows never write; the only same-address clock is in blanking, where the read is not used.
  - Checked with a picture of vertical stripes (the average changes nothing there): power-up d = 0.00 at 1080p and 480i, 0.12 at 720p; presets by name 0.00 to 0.10. HD Analog 6266 cells (was 6581), 17 RAM, 83.2 MHz seed 1, 84.3 seed 2 (router1).
  - **Same speed in every format** (1080p30 is the reference): `sway_ph` has three fraction bits and steps by `sway_a + sway_b` = the K6 step in eighths (60 fields 4/8, 50 5/8, 30 8/8, 24 and 25 10/8). 1080p30: d = 0.00 after 30 fields; 720p60 after 80 fields stands where v1.3.3 stood after 40.
- **v1.0 (2026-08):** built, never flashed.
- **v1.1 (2026-09-29):**
  - Fixes:
    - Added the blanking gate.
    - Twist no longer reads unwritten buffer (was a green wedge).
    - Low Split settings no longer capture a blanking line (was stale/green).
    - The fade now targets black at Y=64 instead of sub-black Y=0.
    - Split and Twist use the full knob resolution (were 9-row / 16-px steps).
  - Controls:
    - Stretch is relative to the split.
    - Fade has a no-fade end.
    - Soft W + Soft merged into Onset.
    - Mix → Sway, Soft → Freeze, Curve+ → Mirror.
    - Curved → Pleat.
    - Spread now reaches the vanishing point.
- **v1.1 on hardware (2026-09-29):**
  - Colours pushed to green/magenta.
  - Occasional thick horizontal glitch lines (a known platform-wide issue, not Drape-specific).
  - 99% LC.
- **v1.2 (2026-09-29):**
  - Fix: chroma is stored as raw 4:2:2 with the hsync-parity-matched read.
  - Mirror removed.
  - Blur is now one-pole (per chroma phase).
  - Sway is folded into Twist's multiply.
  - The source-mux stage is gone, and the fade runs on Y and C only.
  - 4029 LUT standalone (v1.0 was 4551, v1.1 was 4773); 11 EBR.
- **v1.2 on hardware (2026-09-29):**
  - Colours better.
  - Thin dark vertical lines at colour edges, running down the whole drape.
  - Constant waving (Sway defaulted to 250); Ron wants a still drape by default.
- **v1.3 (2026-09-29):**
  - Coherent U/V pairs plus a per-row U/V swap (replacing the parity-forced chroma read).
  - Sway defaults to 0 with a still zone at the bottom of K6.
  - Blur is a one-pole filter on Y/U/V.
- **v1.3 on hardware (2026-09-30):** bugs fixed, **HW-validated, finalized**. Presets are still to be tuned.
- **v1.3.2 (2026-10-18): resolution scaling.** 720p was close but SD fanned far
  less (near-vertical pleats): every row-indexed quantity counted FIELD rows
  (the spread depth, fade and onset tables, sway wavelength, stretch).
  - Rows now count virtual 1080-line units: a Q.8 row accumulator steps per
    active line by 1080 / active field lines (720p 1.5, 480i 4.44, 576i 3.75,
    1080i 2), so split, stretch, fade, onset, sway and the fan depth are the
    same fractions of the height in every mode. The measured height is
    virtual (~1080 everywhere).
  - The split row is the one whose row span holds the split (a fractional
    step can skip an exact value); drape rows lie a full step below it.
  - The lean (Twist + Sway) is in pixels per 1080p row, so its depth is
    divided by the x step: SD uses the virtual depth / 2, 720p the real rows
    below the split (= virtual / 1.5).
  - Pixel scale on purpose: Blur and its 27 px compensation.
  - The capture/replay chroma path (per-row U/V parity swap) is untouched.
  - 1080p is bit-identical (0 differing pixels in the 1080p sim); SD and
    720p now match the 1080p drape.
  - Build (router2, `./build_programs.sh ron drape`): HD Analog 76.55 MHz
    (**seed 4**; seeds 1-3 missed on the pre-existing s2_dx x q multiply, a
    4.3 ns first-hop route), HD HDMI 75.98 (**seed 10, hand-installed**),
    HD Dual 74.50 (seed 1), SD Analog 77.55 / SD HDMI 69.89 / SD Dual 71.05
    (seed 1); 7031-7074/7680 LC (92%), 16/32 EBR.
  - HD HDMI placement: the builder's seed 1 put HSYNC at +0.12 ns from the
    clock (known-bad zone, `tools/hdmi_pin_skew.py`); seeds 2-13 were screened
    and seed 10 (HSYNC +1.36, data -2.59..-1.11) was installed and repacked
    (`vmprog_pack.py --no-sign`). A plain rebuild re-places it -- re-install
    seed 10 (`make ... CONFIG=hd_hdmi SEED=10 ROUTER="--router router2"`,
    then check the skew) or A/B on hardware.


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 83.23, SD Analog 83.20, HD HDMI 79.57, SD HDMI 82.01, HD Dual 83.69, SD Dual 84.78, HD Standalone 84.41, SD Standalone 82.82; HD HDMI HSYNC -1.00 ns.