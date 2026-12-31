# Bajaweave — two swaying line oscillators, woven

**v1.0.0 (2026-10-07): FINAL — signed off by Ron on hardware ("Bajaweave can be finalized").**
Defaults and the "Default Weave" preset (now "Init") are HW-captured (Opposite flow, Shadow depth,
+17% speed); "Slow Drift" and "Frantic Stripes" are hand-written.

## v1.2.0, 2026-12-31 (Ron: "the Source switch goes on S9 in place of Depth")

* **S9 Source = Osc / Camera**, Osc at power-up. Depth is gone and the shadow is
  always on; Slow Drift, Basket Weave and Op Lines had Depth Flat and now show it.
  In Osc the picture is bit for bit v1.1.0 with Shadow: power-up and all eight
  presets, 0 differing pixels at 720p60, 1080p30 and 480i.
* **Camera** (`p_cam`): the picture's brightness, smoothed over about 30 pixels x
  15 lines of 1080p in every format, does two things to both oscillators:
  * it pushes the ribbons sideways, about 80 of 1920 pixels from black to white,
    added to the line's sway offset (`r_push1/2`);
  * it moves the level at which a line becomes band (`r_lvl`): thin lines on
    black, nearly closed ribbons on white.
  The push alone was tried first and did not show a person: with 20 ribbons
  across the screen the coarse brightness of the picture had nothing to do with
  the camera's (correlation about 0.0 on four clips); with the swelling it is
  0.6 to 0.8. A person shows as big shapes, not as a portrait; thin bars show more.
* **Smooth edges.** 1/8 a line of smoothing left spikes at thin level things (a
  fence rail), 1/16 does not. The poles along the line step on every clock: a step
  every second clock drew a comb where push and carrier cancel.
* The top line has no line above it to read, so in Camera it is black.
* **Program type is processing now** (it reads the picture), so the latency has to
  be declared: one pad register on picture and syncs makes it 24 clocks, the same
  in both modes. `lat.sh`: 24 / 24.
* **Size and timing** (LZX's current core): 7,175 cells, 25 block RAM on HD
  Analog; seed 6: 97.1 MHz, seed 1: 98.4. New placement: look for thin
  colour-swapped lines on HD HDMI (layout lottery below).
- Build (stock LZX flow on core 1.0.3, seed 6, 8 of 8): MHz HD Analog 97.10, SD Analog 92.14, HD HDMI 89.68, SD HDMI 103.86, HD Dual 98.37, SD Dual 89.94, HD Standalone 83.44, SD Standalone 80.57; HD HDMI HSYNC -1.30 ns.

## v1.1.0, 2026-12-31 (changes Ron approved on the review page)

* **Presets.** Five added: Ribbons, Basket Weave, Op Lines, Stacked Snakes,
  Slow Loops (values from the work order, rendered at SD, 720p and 1080p).
  "Default Weave" had exactly the power-up values and is now called "Init";
  that makes eight.
* **Same speed in every format.** Motion was stepped once per field, so 720p60
  and SD ran twice as fast as 1080p30. Now a field takes 4, 5, 8 or 10 eighths
  of the 1080p30 step (60, 50, 30, 24/25 fields): the slider's target speed
  (`r_ta`, `r_tb`, `r_tscl`, one operation per register), the cap of the slow
  drift in Flow = Same (`r_dcap`) and that drift's own period (`r_dper`).
  1080p30 is bit-identical, power-up and all presets. The easing of the slider
  stays 1/8 per field. At 24/25 fields the drift cap stays 768 so that the
  speed fits the 13-step product.
* **Speeds in lines per field** in the texts below are those of 1080p30.
* **Size and timing** (LZX's current core): 6,417 cells, 24 block RAM on HD
  Analog, seed 6: 94.8 MHz (seed 1: 97.7); HD HDMI seed 6: 101.8 MHz. Every
  rebuild re-places HD HDMI: look for thin colour-swapped lines there (see the
  layout lottery below).
* The camera bending the ribbons came with v1.2.0.

Build (stock LZX flow on core 1.0.3, seed 6, 8 of 8): MHz HD Analog 94.80, SD Analog 97.31, HD HDMI 101.78, SD HDMI 96.78, HD Dual 103.93, SD Dual 97.89, HD Standalone 85.95, SD Standalone 83.49; HD HDMI HSYNC +0.11 ns.

## What it does
Two phase-modulated carriers draw vertical stripes whose sway travels up or down
the screen. They are layered **Woven** (over/under alternating at every crossing,
by stripe parity) or **Stacked** (osc1 on top), in a fully saturated
complementary colour pair that K3 turns around the wheel.

| Control | Function |
|---|---|
| K1 / K4 | Osc1 / Osc2 bars across the screen (~5–125 at HD) |
| K2 / K5 | Osc1 / Osc2 sway wavelength (~1–17 cycles per screen) |
| K3 | Colour: osc1 hue; osc2 is always its complement |
| K6 | Sway amount (0 = straight lines … ~4× default) |
| S7 | Layering: Woven / Stacked |
| S8 | Edges: dark full-colour outlines + outer-bend highlight |
| S9 | Source: Osc / Camera (the picture's brightness pushes the ribbons sideways and makes them swell); the drop shadow is always on since v1.2.0 |
| S10 | Flow: Opposite (equal counter-speed) / Same (osc2 drifts slowly ahead of and behind osc1, up to 3 lines/field) |
| S11 | Shape: Sine / Triangle (glides over ~0.5 s) |
| P12 | Speed, bipolar: centre = frozen, ends = ~23 lines/field each way, the same vertical speed for both waves (eased) |

## Build notes
- **v1.0.0 build (2026-10-07, bitstreams = the v0.17.0 build, TOML-only repack):** all 6 configs on seed 1 except **SD HDMI = seed 2**
  (seed 1 stalled router2; not a timing miss). Post-route Fmax: HD Analog 89.0,
  HD HDMI 93.6, HD Dual 91.6, SD Analog 98.4, SD HDMI 100.0, SD Dual 87.9 MHz.
  6945/7680 LC (90%), 24/32 EBR, pipeline latency 19 clocks in all modes.
- **HD HDMI layout lottery:** this program has twice shown thin, full-width,
  colour-swapped lines on HD HDMI with one placement and none with another of
  the same netlist (a core TX-pin skew matter, see memory `hdmi_tx_placement_skew`).
  Check HD HDMI on hardware after every rebuild; alternates are packed in
  `out/rev_b/ron/_diag/` (seeds 2–4). To ship an alternate without a rebuild
  re-placing it: copy its `hd_hdmi.bin` into `build/.../rev_b/bitstreams/`, then
  `toml_to_config_binary.py` → `rev_b/program_config.bin` and
  `vmprog_pack.py --no-sign --hardware rev_b`.
- Per-field logic (gain, rates, easing) is STA-timed at the pixel clock: every
  fused abs/compare/multi-term add there has at some point been the HD
  critical path. Keep them one operation per register.

## Community port — fit for the stock SDK (v1.0.2, 2026-10-14)
- The stock LZX SDK builds 8 configs, and its SD Standalone core is ~600 LC
  larger than HD; v1.0.1 packed to 7759/7680 LC there and could not place.
- v1.0.2 replaces the five per-knob smoother instances (K1/K2/K4/K5/K6, ~96 LUT
  + 78 FF each) with ONE shared 3-stage datapath (`p_ksmooth`). A free-running
  sweep keeps each knob's deadband flag current and K1/K4's next eased values
  ready. The guarded field start loads K1/K4 on that clock and runs one apply
  pass over the rest, done 8 clocks later; the gain engine loads at +16. The
  deadband (5 counts), glide (1/8 per field, snap inside half a count) and the
  three snap-to-knob field starts are unchanged.
- Why K1/K4 must land on the field-start clock itself: the carrier
  accumulators free-run through blanking (they reset only at each line's
  avid start), and the first output pixels of the first active line still show
  that history. A version that eased K1/K4 a few clocks late differed in one
  or two pixels at the left end of the first line whenever a knob moved.
- Proven bit-exact against v1.0.1: GHDL side-by-side, 40 frames on a 403 x 201
  raster (a frame length that is not a multiple of 8, so the sweep meets the
  field start at a live slot), knobs and switches changing mid-picture,
  0 mismatches in 3.24 M clocks. A deliberately broken flag freeze was caught
  (159 k mismatches), so the test reaches this logic.
- Packed LC (stock SDK): SD Standalone 7759 → 7455, HD Dual 7176 → 6870.
- **Build seed (stock LZX flow): `[firmware] seed = 6`.** Seeds 1–5 each hung
  nextpnr's router1 in at least one config (a rip-up livelock with no end; LZX's
  build script has no timeout). Seed 6 builds all 8; own HD timing (core
  without the Sync Out generator) is 102.0/103.4/96.4 MHz Analog/HDMI/Dual.

## Resolution scaling (v1.0.3, 2026-10-18)
- Before: the carrier cycle (K1/K4) was fixed pixels, the sway wavelength was
  counted in FIELD lines and the shadow was 12 px, so 720p showed 2/3 of the
  bars at 1.5x the size and SD (480i) showed ~3/8 of the bars with a sway
  wavelength ~2x the screen fraction.
- Now (1080p bit-identical, 0 differing pixels in the 1080p sim):
  - K1/K4 are bar COUNTS across the screen, so the carrier increment is scaled
    x1.5 at 720p and x8/3 at SD (720 px) -- the same number of bars in every
    mode (SD bars are 3/4 as wide relative to the height, filling 4:3).
  - The per-line LFO step is scaled by the 1080-line step per field line
    (720p 1.5, 1080i 2, 480i 4.44, 576i 3.75, ...), so the sway wavelength and
    the flow speed are fractions of the screen height.
  - The sway gain G and the drift rates keep the 1080p values: the swing stays
    the same fraction of the bar spacing (the weave's crossings are the same).
  - The S9 shadow offset follows the height: 12 / 8 / 6 px (1080 / 720p / SD).
  - One shared free-running serial multiplier (`p_vscale`, 4 slots of 13
    clocks) computes the four scaled values; 1080p keeps the direct carrier
    increment (it must change on the field-start clock itself).
- Build (router2, default `./build_programs.sh ron bajaweave`), all seed 1:
  HD Analog 87.50, HD HDMI 94.45, HD Dual 75.17 (critical path is the core's
  SPI peripheral, 11 ns routing), SD Analog 98.42, SD HDMI 88.98, SD Dual
  81.93 MHz; 6890-6902/7680 LC (90%), 24/32 EBR.
- HD HDMI placement screen (`tools/hdmi_pin_skew.py`): HSYNC +1.30 ns, inside
  the known-good window. Still the layout lottery: A/B the new HD HDMI on
  hardware before it replaces the validated v1.0.0 build (kept as
  `.scaling_work/bajaweave_tmp/bajaweave_1.0.0_validated.vmprog`).

## Stock SD Standalone fit (v1.0.4, 2026-10-18)
- v1.0.3 packed to 7719/7680 LC on the stock SDK's SD Standalone and could
  not place. v1.0.4 is bit-exact restructuring; the picture is unchanged.
- **What changed:**
  - **Keyer chroma.** The keyer carries a 1-bit "upper wave is osc2" flag
    instead of both waves' U/V (~200 FFs), and picks the per-field colour at
    the max stage.
    - The hue LUT angle is now copied 5 clocks after the field start. The
      colour then changes on the same clock as before, which matters in the
      power-up field, where the 1920-px default avid overruns vsync.
  - **Carrier increment.** One adder per oscillator serves r_osc*_inc and
    the 1080 direct increment.
  - **Divider.** It reads r_lfo*_st16 directly.
  - **S8 rim band.** It is a registered flag.
  - **router1 hang fixed.** No adder bit takes one net on both inputs any
    more (sign extension in p>>9 + p>>12 and in the chroma 12c / 3c;
    dupin.py now reports 0).
    - Before, router1 hung on stock seed 1 (SD Standalone) and seed 6
      (SD HDMI, SD Dual).
    - Now seeds 1 and 6 each build all 8 stock configs.
- **Packed LC:**
  - Stock SD Standalone: 7719 -> 7504.
  - Other stock configs: 6846-6969.
  - Dev configs: 6890-6902 -> 6673-6693.
- **Stock timing.** Own HD timing (core without Sync Out, seed 6) is
  99.9 / 104.5 / 111.0 MHz (Analog / HDMI / Dual).
- **Bit-exact proof.** GHDL compared v1.0.3 and v1.0.4 side by side on
  data_out every clock, with knobs and switches re-rolled mid-picture every
  field: 0 mismatches.
  - Rasters: 1080p, 720p, 480i and 576i full rasters, plus a 403x201 raster
    at timing IDs 1080p / 720p / 480i / 1080i / 576i.
  - Negative controls are all caught: chroma select one stage early, 1080
    increment one clock late, and hue copy at +4 clocks.
- **Dev build** (router2), post-route Fmax:

  | Config | Seed | Fmax (MHz) |
  |---|---|---|
  | HD Analog | 1 | 80.76 |
  | SD Analog | 1 | 88.08 |
  | HD HDMI | **20** (hand-installed) | 94.30 |
  | SD HDMI | 1 | 86.37 |
  | HD Dual | 1 | 85.37 |
  | SD Dual | 1 | 85.35 |

  All configs use 24/32 EBR.
- **HD HDMI pin skew** (seeds 1-40).
  - Seed 1 had HSYNC at -0.03 ns, which is bad.
  - Seed 20 has HSYNC at **+1.17 ns** and data at <= -1.08 ns, in the
    window. It was installed into `build/.../rev_b/bitstreams/hd_hdmi.bin`
    and repacked with `vmprog_pack.py`; a rebuild re-places seed 1.
  - Other in-window seeds: 18, 23, 37.
  - For information, the HDMI encoder in the other configs (seed 1): HD
    Analog +0.96 / data <= -0.64; HD Dual -0.94 / data -1.68..+0.77.
  - A/B HD HDMI on hardware. Backups:
    `.scaling_work/bajaweave_fit/bajaweave_1.0.3_shipped.vmprog` and
    `bajaweave_tmp/bajaweave_1.0.0_validated.vmprog`.
