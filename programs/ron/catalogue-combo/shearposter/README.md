# Shearposter

Flat-shaded pixel cells, bent by a rolling zigzag or torn into bands; the slider sets how far the picture is pushed sideways.

**P12 (Shear):** amount, glided, squared: width/64 at 0 (30 px HD), ±255 px at ~50%, width/2 (±958 px HD) at 100%

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Cell | 1 px / 2 px / 4 px / 8 px / 16 px / 32 px / 64 px / 128 px | cell width 1 / 2 / 4 / 8 / 16 / 32 / 64 / 128 px, deadbanded |
| K2 | Rows | 1 line / 2 lines / 4 lines / 8 lines / 16 lines / 32 lines / 64 lines / 128 lines | cell height 1 / 2 / 4 / 8 / 16 / 32 / 64 / 128 lines, deadbanded. A cell takes its shade from the average of the camera over its width and the last few lines, so grain does not make it flicker |
| K3 | Dither | Off / 2 px / 4 px / 8 px / 16 px / 32 px / 64 px / Cell | 2×2 ordered dither: Off / 2 / 4 / 8 / 16 / 32 / 64 px / Cell (one threshold per cell; it moves with the shear) |
| K4 | Rate | 0–100% | Zigzag: waves down the frame, squared. 0 = the whole frame sways as one; the default gives 38 waves on a 1080 frame; the top is an 8-line zigzag. Tear: share of the picture torn, from an eighth at 0 (about a quarter at the default) to all of it at 100%. Glided |
| K5 | Luma | 2 / 3 / 4 / 5 / 6 / 8 / 16 levels / Full | how many shades from black to white, spaced so that every step looks different |
| K6 | Chroma | 2 / 3 / 4 / 5 / 6 / 8 / 16 levels / Full | how many colour strengths from grey to full colour. On 2 and 3 levels any clear colour is pushed up to a strong flat one; greys stay grey |
| S7 | Shear | Zigzag / Tear | Zigzag (a triangle wave rolling down the frame, so straight shear segments) / Tear (bands of 16, 32 or 64 lines jump sideways, hold for a moment, then jump again). Both move at the same speed at every video format |
| S8 | Shift | Free / Cells | Free / Cells (offsets rounded to whole cells: the cell grid stays on the screen and the picture steps a cell at a time) |
| S9 | Cells | Lean / Slide | Lean (every line takes its own offset, so cells lean) / Slide (one offset per cell row, so rows slide as rigid strips) |
| S10 | Edges | Fill / Mirror | Fill (the line's own edge pixel) / Mirror |
| S11 | Colour | Together / Split | Together / Split (chroma shears the opposite way, so colour tears away from the picture) |
| P12 | Shear | 0–100% | amount, glided, squared: width/64 at 0 (30 px HD), ±255 px at ~50%, width/2 (±958 px HD) at 100% |

## Presets

- **Default**: small cells in four shades, bent by a rolling zigzag.
- **Torn Mosaic**: big cells, about a third of the picture torn into bands.
- **Sliding Cells**: black and white cells with dither; the rows slide as rigid strips.
- **Two Bit Wave**: fine cells in four shades with strong flat colours and a dither pattern.
- **Misprint**: the strongest flat colours, slipped away from the picture.
- **Shredder**: black and white strips thrown far to both sides.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
