# WAKE — summary

Motion-keyed effects: effects land where the picture moves. Engine = `motion_key.vhd`
(reusable), host = `wake.vhd`. Design notes and phase log: PROGRESS.md. Golden model: model/.

## v1.1.1, 2026-12-31 (Ron: "fix it")
- Crush: luma of 960 and more (over-white) wrapped to 0 and came out black. The top step is now 940 (`E_CRUSH` in p_vid); every other
  step is as before. Checked with a clip brightened past white (14 % of it over 960): no black left. Power-up and all presets d = 0.
- HD Analog 6,699 cells, 19 RAM, 86.1 MHz (seed 2). Latency check PASS, 12.
- Build (stock LZX flow on core 1.0.3, seed 2, 8 of 8): MHz HD Analog 86.13, SD Analog 82.82, HD HDMI 91.46, SD HDMI 83.61, HD Dual 89.56, SD Dual 80.28, HD Standalone 87.91, SD Standalone 90.88; HD HDMI HSYNC -0.95 ns.

## v1.1.0, 2026-12-31 (changes Ron approved on the review page)
- Stir: the bottom 6 % (P12 0..59) is now off. The threshold exponent wrapped in 14 bits and keyed everything; it has 15 bits
  and a flag (`v_t`, `p_off` in p_params). P12 60 and up are bit for bit as before.
- Heat: the x 4 on the key moved ahead of the Detail gate (`rnd_params.heat`: SOFTNESS gain + 2 octaves), so K5 works from the start of
  its travel; S11 Invert reads the palette backwards (`pal_inv`). Same picture at the defaults. K4 Softness still hardly shows in Heat.
- Cloak: `ib` keeps the last pixel that was not keyed and is shown while the key is up (`b_load` in wake.vhd), so movers are wiped out by
  streaks of the background from their left edge. With Key on Invert it is the other way round. It shares Smear's register; at a line's
  start the first pixel is held.
- Preset Spotlight: S7 Presence. "First Look" had the power-up values and is now "Init" (first); all presets store all twelve controls.
- K6 Effect: the label-index decode holds only until the knob has been turned (`k6_live`), so the knob's bottom is Matte.
- Speed: hd_dual missed on every seed (64-73.8 MHz) on LZX's current core. Longest paths: the cut guard's add + compare (now FS_ROW,
  FS_ROW2), the geometry test in GS_IDLE (`geo_diff`, `upd_q`), Solarize in one clock (the effects now take two: `fx`, `ib`), the DETAIL
  peak hold (one stage later, `r5_gate` was a plain delay). The Heat palette is a block RAM table (2 EBR), the mixer inputs are registers.
  Latency unchanged (12). HD Analog 6,695 cells, 19 RAM; HD Dual 7,103 -> 6,820.
  MHz on seeds 1 / 2 / 3: HD Dual 84.6 / 87.5 / 86.0, HD Standalone 86.3 / 82.9 / 85.5, HD Analog 88.6 / 87.9 / 95.1, HD HDMI 83.5 / 92.6 / 87.0.
  Seed stays 2.
- Checked: power-up and the seven published presets d = 0 at 720p60, 1080p30, 1080i and 480i.
- No motion of its own (Wake and Presence are decays and settle by the update rate), so nothing to match between formats.
- Not touched: Crush turns luma above 960 (over white) black, as in 1.0.0. The golden model in model/ does not know the new Heat gate and Cloak.
- Build (stock LZX flow on core 1.0.3, seed 2, 8 of 8): MHz HD Analog 87.91, SD Analog 82.12, HD HDMI 92.58, SD HDMI 88.14, HD Dual 87.46, SD Dual 84.89, HD Standalone 82.91, SD Standalone 78.62; HD HDMI HSYNC -0.69 ns.

## Release 1.0.0 (2026-12-10, community release, stock LZX build)
- Phase 4 switches (Ron: "fix the switches"; the three had done nothing):
  - S7 Mode = Motion / Presence. Presence lets the reference creep toward the picture by a dithered 1/2048 of the
    difference each update (`v_np` + 16-bit LFSR in FS_VDIF), so something that walks in and stops stays keyed for about a minute.
  - S8 Plate = Live / Hold. Hold stops reference writes (`ref_we <= f_seed or not p_plate`), so anything that
    differs from that moment stays keyed.
  - S10 Hold Key (was Track; Ron chose Hold Key). On stops motion-grid writes (`m_we <= f_seed or not p_freeze`),
    so the keyed areas stay where they are. Record field `follow` renamed `freeze`.
  - All three latched once per update (`p_mode`, `p_plate`, `p_freeze`). The Spotlight preset now has S10 off.
- Stock build: `[firmware] seed = 2`, all 8 configs. HD Analog 74.97 MHz, HD HDMI 76.86, HD Dual 76.45,
  HD Standalone 75.96; SD Dual 71.66 (needs 27); SD Standalone passes on the stock fallback (seed 3).
  LC 7,192 / 7,680 at most (SD Dual), 17 block RAM on HD Analog. Seed 1 missed HD Standalone (73.43);
  of seeds 1-9 only seed 2 closed all four HD configs (`.lineup_work/fit/seeds/wake/table.txt`).
- Cloak was still the same as Matte in 1.0.0.
- The router1 / hand-installed seed notes below are from the old fork flow and no longer apply.

## Build (old fork flow, before 2026-12-05)
- **ROUTER1 required**: `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=1200 ./build_programs.sh ron wake`
  (router2 misses or stalls at 88% LC).
- v0.3.0 seeds (router1): HD Analog s1 (75.6 MHz), HD Dual s1 (78.3), SD x3 s1. **HD HDMI = seed 36,
  hand-installed** (77.7 MHz, HSYNC +0.62 ns, data −2.28..−0.92). Of 36 screened seeds, only 17
  (+1.03) and 31 (+0.93) clear ±0.7 ns, and both fail timing. The builder's seed 5 sat at +0.31
  with data straddling the clock. Re-screen + reinstall after EVERY rebuild (the builder reinstalls
  its own seed). If HD HDMI shows thin coloured lines, try the next seed rather than RTL changes.

## Status
v0.3.0 (Phase 3: v3 engine, DETAIL, STEADY, Solarize/Crush/Smear, presets 1–7) built 2026-10-11, not flashed.
Golden TB bit-exact (SD, HD-1080i, STEADY+cut). LC ~7,170/7,680 (93.7%), 17 EBR; HD timing margin ~1–2%.
