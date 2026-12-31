# Mirage: summary

Catalogue combo #4: solarization + displacement mapping. How it works is described in the header of `mirage.vhd`.

## v1.1.0, 2026-12-31 (approved changes of the published-set review)

- **S8 is now Solar: Twice / Once** (was Order, which changed nothing, because a pixel-by-pixel solarize gives the same
  picture before and after a shift). Once = today's picture, bit for bit, and the default and all presets use it.
  Twice = instance A also folds the picture that goes into the line buffer, and instance B folds it again with gain 2 from
  the foot of the first zone (`s_thr_b`, `s_gain_b`). Tried first: the same Threshold and Gain twice (hardly visible at
  low Gain, only noise at high Gain) and Threshold with gain 2 (changes the bright parts only).
- **K5 Smooth works down the picture too.** A column average in front of the line average (`r_col`, `p_map` stages
  8 to 11): one 10.6 value per 4 pixels, out = column + (map - column) / 2^n, and the mean of four outputs goes back. n is K5's
  step (SD one less, as along the line; one less again for interlaced fields). First line of a field: n = 0 (`s_first`), so
  nothing of the last field's bottom gets in. At n = 0 the output is the input, bit for bit. 2 EBR; `no_rw_check` is safe:
  a cell is written while the read is two cells ahead.
- **K1 near 0 stays bright.** `s_base` uses the larger of K1 and 300; the threshold itself still follows K1 to 0.
- **P12 moves the bands.** A phase is added in `solar_fold` stage 5, both instances: (P12 / 4)^2 / 2048 of 1024 a field at
  1080p30, so 1.07 s a band at the top; eighths by timing ID, so the same speed in every format. Under 8 it eases back to 0, and the
  still picture is today's. It steps once a field, at the start of the blanking zone (no active video for 1024 clocks), not on VSYNC.
- **Presets** Heat Haze, Torn Contours and Bands Only have the values they were made with (K5 and P12 up again); with P12 up,
  they now move.
- Latency stays 28 clocks: the three pad stages became the column average. The read bank waits the same three clocks.
- Checked at 1080p30: power-up, Default and the old Bands Only values are bit for bit as in 1.0.1.
- HD Analog: 4,615 cells, 20 EBR, 96.8 MHz (seed 1), 95.4 MHz (seed 2).


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 96.79, SD Analog 93.68, HD HDMI 95.37, SD HDMI 96.33, HD Dual 88.05, SD Dual 88.43, HD Standalone 94.98, SD Standalone 95.17; HD HDMI HSYNC -0.74 ns.