# Starfield

A deep-space parallax starfield: eight layers of bright, shining stars that twinkle, fade in and out, and shimmer through eight palettes. Each star is a white-hot point in a coloured glow, and many throw long thin rays. Near stars are big and sparse, far ones pinpoint dust, and the slider pushes from a slow drift to a hyperspace rush where the nearest stars stretch into lines of light. Optional drifting nebula, Luma Mode (the camera picture drawn in thousands of tiny stars, fine enough for a face) and a Video overlay that puts the stars over your picture.

**P12 (Speed):** Scroll speed on a quadratic curve: a slow drift at 0 (it never stops, so Direction and Depth stay live), a quarter of the top speed at half, a hyperspace rush at full. The top half also switches to the Lively mood: deeper, faster twinkle, faster churn and shimmer. In the top third the nearest stars stretch sideways, one layer after another, up to four times as long at the top. The speed is the same in every video format.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Layers | 1 / 2 / 3 / 4 / 5 / 6 / 7 / 8 | Number of star layers, 1 to 8 (the nearest carry the big flares). In Luma Mode they are counted from the smallest stars up, so the picture is there at every setting: 1 is the finest dust alone, 5 to 8 add the big stars |
| K2 | Density | 0–100% | How many stars (in Luma Mode: how densely the bright parts fill; 100% draws the clearest picture) |
| K3 | Brightness | 0–100% | Star and nebula brightness |
| K4 | Palette | Silver / Candle / Twilight / Neon / Ember / Honey / Rainbow / B&W | Star colour set; each shimmers slowly around its hues |
| K5 | Glow | 0–100% | How far the stars shine: small sharp points to big flares with long rays |
| K6 | Depth | 1 / 2 / 3 / 4 / 5 / 6 / 7 / Max | Parallax spread: how much slower the far layers move |
| S7 | Direction | Left / Right | Stars scroll left or right |
| S8 | Video | Off / On | Stars shine over the input picture and keep their own colour |
| S9 | Luma Mode | Off / On | Draws the picture in tiny stars, small enough to recognise a face: bright parts are packed with bright stars, dark parts have few and dim ones, black stays empty |
| S10 | Background | Off / Deep Space | Off: black; Deep Space: a nebula that changes shape as it drifts, and a gradient |
| S11 | Gate | Off / On | Luma Mode: more contrast, dark greys stay empty; otherwise thins to the bold stars |
| P12 | Speed | 0–100% | Scroll speed, slow drift to hyperspace; top half = livelier twinkle, top third = the near stars become streaks |

## Presets

- **Init**: the power-up picture, silver and blue stars drifting on black.
- **Night Sky**: a few small quiet stars, almost still.
- **Hyperspace**: rainbow stars at full speed, the near ones drawn out into lines of light.
- **Star Portrait**: your camera picture drawn in tiny white stars, a face stays a likeness (Luma Mode with Gate).
- **Over You**: big warm stars shining over the live picture.
- **Nebula**: ember stars on a slowly changing blue cloud.
- **Dust Storm**: a dense, fast storm of golden dust, all layers rushing together.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
