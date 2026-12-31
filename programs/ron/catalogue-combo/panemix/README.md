# Panemix

Splits the picture into sliding or mirrored panes and paints them in heat-camera colours; the slider makes the colours cycle.

**P12 (Heat):** how fast the colours cycle: still at 0, about 4 s a round at 50%, about 1 s at 100%, the same in every video format

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Panes | 1 / 2 / 3 / 4 | 1 / 2 / 3 / 4 vertical panes; at 1 the picture is whole |
| K2 | Wipe | 0–100% | the panes, and what they show, slide across the screen (0–100% of the width, wraps) |
| K3 | Blend | Add / Screen / Multiply / Difference / Overlay | how the panes and the plain picture are blended; shows as soon as Mix is above 0 |
| K4 | Mix | 0–100% | 0: the panes alone; 100%: the panes blended with the plain picture |
| K5 | Palette | Thermal / Ironbow / Plasma / Rainbow / Ice / Night Vision / White Hot / X-Ray | the colours |
| K6 | Range | 22–200% | how much of the palette the picture uses: 100% = black to white over the whole palette; above, it goes round again; at the bottom the picture stays visible in a few close colours |
| S7 | Style | Repeat / Mirror | Repeat: the centre of the picture in every pane (filmstrip) / Mirror: every second pane mirrored; with 1 pane the whole picture is flipped |
| S8 | Luma | Palette / Keep | the palette's brightness / the picture's own brightness under the palette's colours |
| S9 | Index | Luma / Diff | colours follow the brightness / the difference between the panes (mixed) and the plain picture |
| S10 | Invert | Off / On | palette reversed |
| S11 | Iso | Off / On | thin black contour lines at each eighth of the palette, like a weather map; they come from a smoothed copy of the picture, so flat areas stay clean |
| P12 | Heat | 0–100% | colour cycling speed: still at 0, about 1 s a round at 100% |

## Presets

Default, Mirror Heat, Quad Plasma, X-ray Strip, Rainbow Film, Night Flip.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
