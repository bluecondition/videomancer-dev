# Oracle

A divinatory eye opening in a wall of static between two spectra: chirped rainbow bars with absorption lines above, a bevelled window of grain, streaks, sparks and rings in the middle, with the live picture behind the grain when you want it, an opening mandorla eye with a white rim and rainbow corona, and swaying horizon bands (or a perspective floor reflecting the eye) below. Tear rips whole rows sideways.

**P12 (Vision):** The eye opens from a glowing hairline slit to an almond to a full circle; the corona, rings, sparks, bar ripple and band sway all swell with it.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Size | 0–100% | Eye height (the eye can outgrow the window at max) |
| K2 | Gaze | 0–100% | The eye wanders on a slow Lissajous; 0 = fixed at centre |
| K3 | Aura | 0–100% | Rainbow corona width and ring density. At the top it reaches about three eye widths out and fades away before it ends |
| K4 | Static | 0–100% | At 100 % the window is all static, in long streaks. Turned down, the grain gets finer and the live picture comes through it, until at 0 it stands clear behind the eye. Sparks and rings stay on top |
| K5 | Flow | 0–100% | One speed for every drift, the same in every video format; 0 = still (the static still boils) |
| K6 | Spectrum | 0–100% | Density of the top bars and bottom bands |
| S7 | Tear | Off / On | Random bursts of rows torn sideways, plus jagged seams. A torn band is on screen about 60 % of the time at 1080p, less at lower resolutions |
| S8 | Eye | Lens / Iris | Bands bowed through a lens, or iris rings with a pupil |
| S9 | Moire | Off / On | Sliding line screens over the bars and bands |
| S10 | Horizon | Flat / Deep | Flat swaying bands, or a perspective floor with haze and the eye reflected |
| S11 | Palette | Spectrum / Opal | Full spectrum, or a cool green-to-violet fold |
| P12 | Vision | 0–100% | The eye opens: hairline slit -> almond -> full circle |

## Presets

- **Oracle:** the look it starts with.
- **Slit of Light:** the eye shut to a glowing slit.
- **Full Vision:** a full circle, moire and tears.
- **Iris:** rings and a pupil over flat bands.
- **Opal Moire:** the cool palette with sliding lines.
- **Opal Iris:** a wide open iris in the cool palette.
- **Curtain:** a tall slit, the widest bars, tears, the live picture faint in the snow.
- **Keyhole:** the smallest eye, dense bars, the live picture clear behind it.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 68 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
