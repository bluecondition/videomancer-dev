# Flutter

The picture falls into flat tones and each tone wobbles by itself; the slider bends the waves from level to rippling.

**P12 (Twist):** at 0% the waves lie level across the screen; further up they tilt and break into ripples (257 px a wave at 100%). Glided

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Wobble | 0–255px | how far the tones are pushed sideways, 0–255 px at 1080p (the same share of the picture in every format) |
| K2 | Waves | 0–100% | number of waves down the screen, from none (the whole picture sways together) to about 17. The first half of the knob holds the big slow waves (up to about 4), the rest the ripples. Glided |
| K3 | Speed | -100–100% | bipolar, squared, ±2.3% centre deadband. One wave passes in about 7 s at 30% from centre, 1.7 waves a second at the ends; the same in every video format |
| K4 | Luma | 2 / 3 / 4 / 6 / 8 / 12 / 16 / Full | number of brightness levels. Also the bands: each level slides as one piece |
| K5 | Chroma | 2 / 3 / 4 / 6 / 8 / 12 / 16 / Full | number of colour levels: few levels give a few strong poster colours, 16 soft steps, Full the camera's own colours |
| K6 | Spread | 0–100% | how far apart the bands are: up to (N−1)/N of a cycle (Phase), or a gain of 0.125–1.12 (Amp) |
| S7 | Bands | Phase / Amp | Phase: band k of N is k/N of a cycle × Spread ahead / Amp: band gain 0.125 + level × Spread (dark bands calm, bright bands swing) |
| S8 | Wave | Smooth / Snap | Smooth: sine / Snap: a flat-topped wave, so lines jump between two offsets |
| S9 | Chroma | Together / Quarter | Together / Quarter: chroma reads a quarter wave apart (fringes) |
| S10 | Edges | Fill / Mirror | Fill: reads off the line take its own edge pixel / Mirror |
| S11 | Dither | Off / On | Off / On: a 2×2 ordered dither, applied before the wobble so it travels with the picture |
| P12 | Twist | 0–100% | horizontal phase step: 0 = pure line wobble, up = 2-D ripple (257 px a cycle at 100%). Glided |

Bands and colour levels are picked from a smoothed copy of the picture, so camera grain doesn't break up the pieces; real edges stay sharp.

## Presets

- **Default**: 16 tones sliding apart in a snapped wave, with colour fringes.
- **Band Slide**: four tones in strong flat colours, sliding far apart in smooth waves.
- **Ripple Fringe**: a finer ripple in both directions, colour trailing a quarter wave behind.
- **Amp Steps**: two tones in two or three bold colours, dithered; bright parts swing, dark parts stay.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
