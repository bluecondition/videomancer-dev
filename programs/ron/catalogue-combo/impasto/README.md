# Impasto

Edge-keeping brush smoothing with stroke relief, warped by drifting value noise; noise can steer the brush instead.

**P12 (Amount):** Warp: displacement up to ±255 px. Steer: share of the picture flipped, none at 0 up to half at 100

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | noise cell size, smoothly from 4 px to 512 px at 1080p, each seventh of the knob doubling it (43% = 32 px). The field zooms about the middle of the screen |
| K2 | Drift | 0–100% | noise field scrolls vertically, at the same speed in every video format |
| K3 | Stroke | 0–100% | noise cells stretched horizontally, smoothly from ×1 to ×8 (33% = ×2, 67% = ×4) |
| K4 | Brush | 0–100% | window 4–64 px each side, exponential (0% 4, 50% 16, 75% 33, 100% 64); the vertical brush drags about half that many lines |
| K5 | Edge | 0–100% | 0 = plain box blur of both windows … 100 = hard nearest-mean pick; also the step that stops the vertical brush |
| K6 | Relief | 0–100% | brush-stroke relief, up to 2×. Below the middle the light comes from the side only; from the middle up light from above comes in as well, from nothing to full at 100%, so bright strokes stand up in every direction. 0 = none |
| S7 | Noise | Warp / Steer | Warp: noise displaces the picture / Steer: noise flips the pick |
| S8 | Field | Smooth / Blocky | smooth value noise / hard cells |
| S9 | Pick | Nearest / Farthest | nearest mean / farthest mean (haloed oil) |
| S10 | Relief | Right / Left | light from the right / left; with K6 above the middle from the upper right / upper left |
| S11 | Knife | Off / On | luma posterized to 8 steps |
| P12 | Amount | 0–100% | Warp: displacement up to ±255 px. Steer: share of the picture flipped, none at 0 up to half at 100 |

## Presets

Default, Wet Canvas, Palette Knife, Halo Oil.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
