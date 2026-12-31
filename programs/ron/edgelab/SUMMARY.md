# Edge Lab

## v1.4.0, 2026-12-31 (approved changes of the program review)

- **S11 Gradient is a full drawing.** S20 compose: a Gradient line is the same thick, sensitivity-tested line as in Binary (`a19_bit`), so K1
  and P12 act on it; its shade is `gs` = edge strength (|g|max / 16, before Posterize) on a quarter-level floor, saturating at 15. S10
  Overlay is tested first, so it lies over the camera. Invert: full-colour ground, strong edges dark. Default with S11 on: mean luma 71 ->
  119, lines as wide as in Binary.
- **P12 Sensitivity thins evenly.** The line buffers hold the luma before Posterize; the small colour Sobel (`h_gx`, `h_gy`) therefore
  measures the real edge, on exactly the row of the line test, and |gx| + |gy| >= level (`s_lev`) goes to S18 through `st_s` / `st_w`
  (Fine: half the level keeps a line going next to an accepted one). The old test on the posterized strength is gone (it had four
  steps). Level = 20 + x/8 + 3/16 of x over 512, x = 1008 - P12; from 1008 up everything passes. Mean luma of the default drawing at 100 /
  75 / 50 / 25 / 0 %: 193, 179, 146, 98, 80 (before: 193, 178, 178, 153, 87). Level x 1.25 at 720p and x 1.5 in SD, where the same edge
  spans fewer pixels.
- **S7 Smooth comes before Posterize** (S8: blur or raw, then the mask). Lit share at the default falls by a third with S7 on; it hardly
  changed before.
- **Heat** reads the real strength: / 32 as before from Off to 16 levels, / 16 at 8 levels and fewer, where every line used to be a big step.
  Posterize Off is bit for bit the same. **Compass** takes its direction from the real edge (Hairline Sketch d = 20, same lines, some hues move).
- **Knob bottom** K1, K5, K6: a label index counts only until the knob has moved once (`s_live*`).
- **Dry side of the mix** is neutral outside the picture (`vr_q2`).
- **Presets**: Init first; new Chalk Embers (Chalk, Heat, Gradient, Smooth), Pen and Ink (Invert, Smooth), Lead Lines (Overlay, Invert, Chalk).
- **no_rw_check** on all ten memories. The luma read pointer runs one column ahead of the write pointer, the magnitude, direction, accept and
  dilate pointers two; all stop together at the line's end with the read pointer still ahead; the ring reads 20 behind. Never the same address.
- Same speed: nothing moves by itself.
- Checks: 1080p30 faces and street, power-up, Contour Map, Ghost Contours d = 0.00. 480i power-up d = 0.00. Latency check PASS, 24.
- Size 5,411 cells, 30 RAM (HD Analog, as before). Fmax HD Analog 83.9 MHz (seed 1), 83.3 (seed 2).


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 83.89, SD Analog 86.79, HD HDMI 81.36, SD HDMI 83.98, HD Dual 80.67, SD Dual 82.20, HD Standalone 77.39, SD Standalone 83.49; HD HDMI HSYNC -0.86 ns.