# Warpfield

A radial starfield: 6 zoom shells stream stars out of (or into) a vanishing point that can wander, each one a white-hot point in a coloured glow, growing eightfold from a pinpoint to a big flare with long thin rays as it approaches, in 8 shimmer palettes. Optional Deep Space nebula that changes shape as it drifts, Luma Mode (the camera picture drawn in flying stars), and stars laid over the live video.

**P12 (Warp):** Flow speed on a quadratic curve: a barely visible creep at 0 (the flight never stops), a slow cruise at 10%, hyperspace at full. Above 50% the stars also get livelier. The speed is the same in every video format.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Layers | 1 / 2 / 3 / 4 / 5 / 6 | How many zoom shells of stars are active |
| K2 | Density | 0–100% | How many stars (in Luma Mode: how densely they draw the picture) |
| K3 | Brightness | 0–100% | Star brightness |
| K4 | Palette | Silver / Candle / Twilight / Neon / Ember / Honey / Rainbow / B&W | One of 8 star colour sets |
| K5 | Size | 0–100% | How far the stars shine: small sharp points to big flares |
| K6 | Drift | 0–100% | How far the vanishing point wanders (0 = locked centre) |
| S7 | Direction | Toward / Away | Stars fly toward you or recede into the distance |
| S8 | Video | Off / On | Stars shine over the live video and keep their own colour |
| S9 | Luma Mode | Off / On | Draws the picture in stars: they shine where it is bright and go out where it is dark |
| S10 | Background | Off / Deep Space | Off: black; Deep Space: a nebula that changes shape as it drifts, and a gradient |
| S11 | Gate | Off / On | Luma Mode: harder contrast, dark greys stay empty; otherwise only the bold stars |
| P12 | Warp | 0–100% | Flow speed, from a creep to hyperspace; top half = livelier twinkle |

## Presets

- **Init**: the power-up picture, five layers of twilight stars over the nebula.
- **Cruise**: calm silver stars and nebula, a gently wandering course.
- **Hyperspace**: dense, big rainbow stars at full speed.
- **Star Portrait**: your camera picture drawn in white flying stars (Luma Mode with Gate).
- **Star Drift**: warm glowing stars flying out of the live picture.
- **Retreat**: ember stars sinking away into the nebula.
- **Tunnel Weave**: dense green and magenta stars whose centre swings wide from side to side.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
