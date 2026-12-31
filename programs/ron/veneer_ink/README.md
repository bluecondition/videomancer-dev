# Veneer Ink

Re-renders video as flat ink mattes with three line layers: region outline, sketch strokes and thin contours.

**P12 (Levels):** how many brightness levels the picture is cut into. At 2 it is two big flat shapes; at 8 the mattes follow most of the picture's detail.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Palette | Stone / Timber / Tide / Moss / Hide / Ember / Orchid / Paper | In Source it picks the ink: Stone black, Timber sepia, Tide navy, Moss green, Hide olive, Ember dark red, Orchid plum, Paper petrol (with white ink, light tints of the same colours). The ink colours the lines, the black ground and the drawing on blank paper. In Tint, Palette and Patchwork it chooses the colours of the regions, and the ink is plain black or white. |
| K2 | Hue | 0–360deg | Turns every colour round the colour wheel in 16 steps. |
| K3 | Sketch | 0–100% | Broad pen strokes along the dark side of edges. Off at the bottom of the knob; low gives a few strokes on the strongest edges, high gives thick shading on every edge. |
| K4 | Colour | Source / Tint / Palette / Patchwork | Where the fill colours come from. Source uses each region's own colour, Tint turns the region's hue, Palette uses the palette's colour for each level, Patchwork gives regions of different colour different palette entries. |
| K5 | Contour | 0–100% | Thin connected contour lines on edges. Off at the bottom of the knob; turning it up finds fainter edges. |
| K6 | Outline | Off / Thin / Medium / Bold | Ink line around every flat region: off, or thin, medium or bold. |
| S7 | Ground | Black / Colour | Black makes the darkest level a black ground (or the ink colour, see K1). Colour keeps its colour. |
| S8 | Thresholds | Fixed / Adaptive | Fixed cuts the levels at equal brightness steps. Adaptive balances them so each level covers about the same area of the picture; a large flat tone, such as a dark backdrop, counts as one level and the rest of the picture gets the others. |
| S9 | Ink | Black / White | Colour of all three ink layers: black or white, or a dark or light tint picked with K1 in Source. |
| S10 | Strokes | Dark Side / Both | Dark Side puts sketch strokes only on the dark side of an edge. Both adds thinner strokes on the light side and draws the contour lines twice as thick. |
| S11 | Paper | Colour / Blank | Blank replaces the colour fill with plain paper (white under black ink, black under white ink), leaving a line drawing. |
| P12 | Levels | 2–8 | Number of brightness levels: from 2 big shapes up to 8 detailed ones. |

## Presets

Patchwork, Two Tone, Contour, Chalk, Outline, All Lines, Blank Paper, Palette Ink.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 84 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
