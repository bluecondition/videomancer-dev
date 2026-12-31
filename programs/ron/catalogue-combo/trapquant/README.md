# Trapquant

Your picture leaning back like a road, mirrored to the sides and cut to a few shades. The slider tilts it to a vanishing point.

**P12 (Tilt):** up narrows the top and widens the bottom, down the other way round, glided. At either end the narrow side shrinks to 6% of the screen, a vanishing point, whatever K1 and K2 are

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Top | 25–225% | width of the picture at the top, 25..225% (the display shows the real width), glided |
| K2 | Bottom | 25–225% | width at the bottom, 25..225%, glided |
| K3 | Slide | -50–50% | horizontal slide, ±½ of the measured width, in source space (wide rows move further: the trapezoid shears), glided |
| K4 | Luma | 2 / 3 / 4 / 5 / 6 / 8 / 16 levels / Full | number of brightness levels; black and white are always among them. Turn K6 down to see the steps bare |
| K5 | Chroma | 2 / 3 / 4 / 5 / 6 / 8 / 16 levels / Full | number of colour strengths, grey included; greys stay grey. 2 and 3 levels give strong flat colours |
| K6 | Dither | 0–100% | how much the steps are broken up by a fine pattern; at 0 they are hard, at 100% they blend. No effect on Full |
| S7 | Edges | Fill / Mirror | Fill (the row's own edge pixel) / Mirror (mirrored tiles at any width) |
| S8 | Order | Source / Screen | dither cells keyed to the source (they stretch with the keystone) / to the screen (they stay put) |
| S9 | Ramp | Off / On | brightness steps shift up and down with the width of each row, so the shades drift through the picture as the shape moves |
| S10 | Dither | 2x2 / Lines | 2x2 Bayer (2-px cells) / alternate lines |
| S11 | Chroma | Poster / Keep | posterized / kept |
| P12 | Tilt | -100–100% | ±100% of the screen width: up narrows the top and widens the bottom; 6% at the narrow end of either extreme, glided |

## Presets

- **Default**: a gentle lean with mirrored sides, nearly full shades.
- **Road Ahead**: the ground rushes at you from a far, mirrored horizon.
- **Screen Bands**: four hard shades, few colours.
- **Soft Lean**: a wide picture leaning to one side, in full shades and its own colours.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
