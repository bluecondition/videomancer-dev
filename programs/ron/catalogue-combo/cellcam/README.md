# Cellcam

The camera picture cut into coloured cells with inked outlines; the slider grows the cells from tiny dots to big blocks.

**P12 (Cell):** the size of the pixelation cells, from tiny 2-pixel cells at 0% (almost the live picture) to big blocks at 100%. The grid is centred on the screen, so sweeping the slider zooms the pixelation in and out about the centre.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Crawl | 0–100% | Adds TV-style dot crawl along the edges; past 50% it spreads over the whole picture. 0% is clean. |
| K2 | Shape | -100–100% | Shape of the cells: flat and wide at -100%, square at 0, tall and narrow at +100%. |
| K3 | Gain | 0–100% | Strength of the outlines, from faint at 0% to bold, heavy edges at 100%. With S8 on Raw the faintest steps (camera grain) drop out above 69%, so the top of the knob is a bold ink drawing. |
| K4 | Width | 1–8px | Thickness of the outlines, from 1 to 8 pixels. |
| K5 | Hold | 1–16x | How many cells share one colour, from 1 (each cell its own colour) to 16, giving broad blocks of colour behind the pixelation. |
| K6 | Smear | 0–100% | Colour drags behind the picture, up to 127 pixels; past 25% it also bleeds across into each new block. The left edge of the picture keeps its own colour. |
| S7 | Edges | Over / Only | Over: outlines drawn over the pixelated picture. Only: the outlines alone on plain paper. |
| S8 | Source | Cells / Raw | Cells: outlines trace the steps between neighbouring cells. Raw: outlines trace the edges of the live picture. |
| S9 | Chroma | Cells / Live | Cells: each block keeps one stored colour. Live: the colour flows down line by line inside the blocks. |
| S10 | Ink | Black / White | Draws the outlines in black or in white ink. |
| S11 | Tint | Colour / Mono | Colour: outlines take the cell colour. Mono: outlines are plain black or white. |
| P12 | Cell | 0–100% | Cell size from 2 pixels to big blocks; the pixelation zooms about the screen centre. |

## Presets

- **Default**: the power-up setting: live edges in black over small, smeared cells.
- **Comic Cells**: a clean mosaic of flat cells with black outlines.
- **White Wire**: white cell outlines alone on black.
- **Live Outlines**: the camera's own edges as fine white lines on black.
- **Raw Crawl**: the camera picture with ink edges and dot crawl.
- **Live Blocks**: big square blocks, their colour flowing down inside them and bleeding sideways.
- **Thick Sketch**: a thick chalk drawing of the edges.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
