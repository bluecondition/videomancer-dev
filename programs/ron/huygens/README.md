# Huygens

Every edge in the picture sends out waves: rings of colour that hug each outline, meet, and travel.

**P12 (Rings):** the width of the bands, from a few wide bands to fine rings.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Level | 0–100% | Where in the picture's tones the outline is cut, from the dark end to the bright end. The outline is where the waves start. |
| K2 | Palette | 8 palettes | The colours of the bands: Night, Spectrum, Solar, Candy, Lagoon, Frost, Op, Ember. |
| K3 | Detail | Low / Medium / High / Full | How much of the picture's detail the outline keeps. Low gives large calm shapes; Full follows fine detail. |
| K4 | Grow | Even, 1–7 | Even keeps every ring the same width. Higher settings make the rings widen with distance from the outline, starting nearer to it. |
| K5 | Flow | −100–+100% | The rings travel: still at the centre, toward the outline below it, away from the outline above it, faster toward either end. |
| K6 | Video | 0–100% | Camera strength: how far the picture's tone bends the rings. At 0% the rings follow only the outline's shape. |
| S7 | Levels | One / Three | One cuts a single outline at Level; Three cuts three outlines, at Level and at two brighter tones. |
| S8 | Draw | Bands / Lines | Bands fills the rings with colour; Lines draws each band's edge as a bright line on a dark ground. |
| S9 | Shade | Flat / Round | Flat bands, or each band shaded like a rounded tube. |
| S10 | Waves | Through / From Edge | Through runs one sweep of colour on through the outline, from inside to outside; From Edge sends the bands out from the outline on both sides. |
| S11 | Source | Video / Osc | Video uses the live input; Osc uses a built-in slowly drifting pattern instead. |
| P12 | Rings | 0–100% | The width of the bands, from wide (about a twelfth of the screen height) to fine. |

## Presets

Init, Contour Lines, Solar Tubes, Three Levels, From The Edge, Op Ripples, Deep Field, Oscillator.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 48 clocks (`processing_delay_clks`). The picture is drawn 13 lines below the input; the
  top 11 lines are black.
- No frame memory: the distance to the nearest outline is rebuilt every field from one stored line and a short
  list of where last field's outlines crossed each column.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
