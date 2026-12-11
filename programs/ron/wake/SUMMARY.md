# WAKE — summary

Motion-keyed effects: effects land where the picture moves. Engine = `motion_key.vhd`
(reusable), host = `wake.vhd`. Design notes and phase log: PROGRESS.md. Golden model: model/.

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
- Not flashed on the stock core. Cloak is still the same as Matte (README says so).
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
