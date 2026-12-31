# Ziffern

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **The wall no longer splits in the middle.** The cell hash (`p_hashMix`, H1..H3, then `p_gen`) now mixes with additions as well as
  XOR: x + (x<<3); xor >>5, + <<7; xor >>7, + <<4; xor >>7. Its top two bits pick the depth plane, bits 0..11 the change time; the digit
  (`p_hashB`) stirs the generation number into the same hash. Model over 28 number sets and twelve neighbour directions: depth, change
  time and digit agree with a neighbour's no more often than chance (the old hash shared the depth two cells along 88 % of the time).
  The review's own replacement still left 40 % on one diagonal with number set 0, so the shifts were searched again. A digit repeats itself
  at a change 1 time in 9. Every number set shows other digits. Four more clocks: latency 12 -> 16.
- **S7 Luma Mod works at every Zoom.** Engine state E_RT: with S7 on, a zoom progress e below 680 becomes 340 + e/2. At Zoom 100 % the
  bright cells stand a third of the way in; the slider moves them at half pace until it catches up (Zoom 33 %), then as before. No dead
  stretch. Luma Pop (progress 723) keeps its geometry.
- **K1 Color is blended** (`p_hue`): 64 samples per field are summed, K1's low six bits of them from the next of the 16 colours. Today's
  colours sit at K1 = 32 + 64 n. Default 382 -> 352, the same colour.
- **Presets**: Slow Drift Change Rate 60 -> 100 (it stood still), Amber Terminal Color 160 -> 224 (true amber). Init first.
- **Same speed in every format** (1080p30 unchanged): the change clock s_T counts eighths, 4 per step at 60 fields, 5 at 50, 10 at 24 / 25.
  720p60 after 2 N fields = the 30-field stepping after N, d = 0.00.
- **no_rw_check on the four level buffers**: the read address is the write address one clock later, and a write only happens when the cell
  column has just changed, so the two are never equal. Transparency cells 0.
- **Left edge**: nothing is lit outside the picture, so the end of a line throws no glow on the first three columns of the next (there is no
  1-2-1 filter in this program, so no other dark column).
- Size 6,161 cells, 12 RAM (HD Analog). Fmax HD Analog 85.5 MHz (seed 1), 84.3 (seed 2); HD Dual 82.5 (seed 1; 77.1 before).


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 85.49, SD Analog 84.18, HD HDMI 81.73, SD HDMI 84.83, HD Dual 82.48, SD Dual 87.00, HD Standalone 86.51, SD Standalone 79.66; HD HDMI HSYNC -0.78 ns.