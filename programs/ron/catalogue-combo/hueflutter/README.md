# Hueflutter

Luma-band wobble of a hue-spun, saturation-scaled picture, posterized with a 2x2 dither; hue can ride the wobble phase.

**P12 (Spin):** how fast the colours turn, backward left of the centre and forward right of it, faster toward the ends (about 1.1 s a turn). At the centre the colours stand still (small deadband). Away from the centre the wave rolls faster too: a cycle takes 5.5 s at the centre and 1.4 s at both ends.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Wobble | 0–255 px | displacement amplitude, 0–255 px (default ≈ 112 px) |
| K2 | Waves | 0–100% | number of waves down the screen: the first half of the knob goes from none to about four big slow waves, the second half to about 17 fine ripples. Glided |
| K3 | Hue | 0–360° | base hue rotation, 0–360°. 0 = unrotated |
| K4 | Sat | 0–400% | saturation 0–400%, 100% = unity |
| K5 | Luma | 2 / 3 / 4 / 6 / 8 / 12 / 16 / Full | brightness levels; Full = the picture's own |
| K6 | Chroma | 2 / 3 / 4 / 6 / 8 / 12 / 16 / Full | colour levels across the full range of each colour channel; grey stays grey at every step. 2 and 3 turn even pale colours into a few bold ones; Full = the picture's own |
| S7 | Bands | Phase / Amp | Phase: band k of 8 is k/16 of a cycle ahead / Amp: band k swings (k+1)/8 of K1 (dark bands calm, bright bands swing) |
| S8 | Order | Dither In / Dither Out | Dither In: chroma posterized before the hue rotation (the colour lattice spins), dither pattern travels with the picture / Dither Out: posterized after it (a fixed palette the colours snap between), dither pattern fixed to the screen |
| S9 | Chroma | With / Quarter | With / Quarter: chroma reads a quarter wave apart (fringes) |
| S10 | Hue | Static / Ripple | Static / Ripple: the hue follows the wobble phase (rainbow ripples) |
| S11 | Quant | Plain / Dither | Plain / Dither: 2×2 ordered dither (cells 2 px wide) |
| P12 | Spin | -100–100% | hue spin speed, bipolar, squared. Still at the centre (small deadband); the ends ≈ 1.1 s a turn. Also rolls the wave faster, up to about four times at both ends |

At the sides the picture is mirrored, so it runs on to the edge of the screen while it wobbles. Spin and roll have the same speed in every video format.

## Presets

Default, Rainbow Jelly, Grey Static, Posterwave.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 32 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
