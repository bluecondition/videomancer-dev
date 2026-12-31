# Teletext

Video redrawn as 8x8 ASCII or block-dither glyphs per cell, with datamosh bars and per-line shear tearing the glyph raster.

**P12 (Reveal):** turns the picture into letters cell by cell, like a teletext page loading: at 0 all video, in between a patchwork, at 100% all letters

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Bars | 0–100% | fraction of glyph bands displaced (datamosh), re-rolled every frame |
| K2 | Distance | 0–1020px | band displacement, up to ±1020 px; wraps inside the picture |
| K3 | Cell | 8 px / 16 px / 32 px / 64 px | glyph cell 8 / 16 / 32 / 64 px (default 32) |
| K4 | Contrast | 0–400% | luma → glyph density; 100% maps white to the densest glyph, up to 400% |
| K5 | Shear | 0–30px | per-line sideways shear, ±30 px |
| K6 | Rate | 0–100% | Wave: wave speed. Tear: fraction of lines torn |
| S7 | Ink | White / Black | white glyphs on black / black glyphs on white |
| S8 | Colour | Mono / Cell | mono glyphs / each glyph in the nearest of the seven teletext colours: red, green, yellow, blue, magenta, cyan, white. Greys go white (black with S7 on Black) |
| S9 | Mosh | Video / Cells | bands displace the video / bands displace whole glyph cells |
| S10 | Shear | Wave / Tear | Wave (triangle) / Tear (random per line) |
| S11 | Glyphs | ASCII / Blocks | ASCII ramp / block-dither set |
| P12 | Reveal | 0–100% | share of the cells that show their letter instead of the video; every cell flips at its own point of the slider |

## Presets

- **Default**: coloured letters on black; now and then a row slips sideways.
- **Bright Text**: the same page, brighter and quite still.
- **Torn Blocks**: small grey dither blocks and video, torn line by line.
- **Paper Print**: dark letters on white paper, a little over half the page loaded.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 60 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
