# Etchwarp

Edge lines over a noise-warped, pixelated picture. The lines bend with the picture, or trace the blocks; the noise can move the cells or the content.

**P12 (Flow):** The noise pushes harder and drifts faster at the same time, for the picture and the lines

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Threshold | 0–100% | How strong an edge must be to become a line: at 0% nearly everything is outlined, at 100% almost nothing |
| K2 | Ink | 0–100% | Strength of the edge lines |
| K3 | Noise | 0–100% | How far the wobbly noise pushes the picture and its lines |
| K4 | Speed | 0–100% | How fast the noise pattern drifts (the same speed in every video format) |
| K5 | Cells | 0–100% | Pixel block width (1 to 64 px at 1080p; the same size relative to the screen height at 720p and SD) |
| K6 | Rows | Square / Wide / Wider / Strip | Pixel block shape: square to wide strips |
| S7 | Lines | Only / Over | Off: edges only on black; On: edges over the picture |
| S8 | Noise Moves | Content / Cells | Off: noise moves the content; On: noise moves the block grid |
| S9 | Pixelate | All / Luma | Off: pixelate everything; On: pixelate brightness only |
| S10 | Line Colour | White / Source | Off: plain white lines; On: lines in a fuller version of the picture's own colour, a little darker |
| S11 | Edges From | Smooth / Blocks | Off: lines follow the shapes in the picture, across and down; On: lines along the upright sides of the blocks |
| P12 | Flow | 0–100% | Noise flows faster and stronger |

## Presets

- **Default**: the power-up look, a drifting warp in fine strips with hardly any lines. Turn K1 down for more lines.
- **Block Etch**: only the lines, along the sides of large blocks, in the picture's colours.
- **Boiling Grid**: square blocks with white sides, shaken by the noise.
- **Sharp Colour**: large grey blocks under sharp colour, with white outlines.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 16 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
